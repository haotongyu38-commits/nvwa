#pragma once
#include <nvwa_common/b130_stack_core.hpp>
#include <nvwa_common/b130_seam_core.hpp>
#include <nvwa_common/b130_material_regions.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/physical_preview.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <functional>
#include <optional>

namespace nvwa {
// Optional second material for two current, independently segmented layers.
struct StackUpperMaterial {
  cv::Mat mask;
  int color;
  int at(int x,int y,int lower_color)const{return mask.at<uint8_t>(y,x)?color:lower_color;}
};
struct B130StackPreview {
  std::vector<LocalCube> cells;
  std::array<std::array<double,4>,2> boxes{};
  b130_stack::Evidence evidence;
  int trials=0;
  size_t sampled=0,valid=0,planes=0,rays=0;
  double median_z=0.,height=0.;
  const char* reason="NOT_RUN";
  std::vector<PhysicalSample> evidence_samples;
  cv::Mat evidence_mask;
};
// The same native RGB-D acquisition and original YOLO mask as the old ladder.
// Search uses measured plane normals. A seed may come from independent
// current depth fits that already passed their layer checks.
// All results are DISPLAY_ONLY.
template<class Depth,class Budget>
inline B130StackPreview b130StackPreview(const std::vector<PhysicalSample>& samples,
    const MeasuredCuboid& measured,const Eigen::Vector3d& up,
    const cv::Mat& mask,const cv::Mat& hsv,double sx,double sy,
    const cv::Mat& K,const cv::Mat& D,const cv::Rect& box,int color,
    Depth depth,Budget budget,int padding_divisor=3,
    const StackUpperMaterial* upper=nullptr,
    const std::function<bool(const B130StackPreview&)>& accept={},
    const cv::Mat& lower_mask={},const std::vector<b130_stack::Ax>& observations={},bool separate_yaw=false,
    const b130_stack::Fit* measured_seed=nullptr){
  using namespace b130_stack;
  B130StackPreview out;
  if(samples.size()<150||samples.size()>1600||color<0||color>1||!up.allFinite()||
      std::abs(up.norm()-1.)>1e-5||mask.type()!=CV_8UC1||hsv.type()!=CV_8UC3||
      !(sx>0.&&sy>0.)||box.area()<=0){out.reason="INVALID_INPUT";return out;}
  if(upper&&(upper->mask.type()!=CV_8UC1||upper->mask.size()!=mask.size()||
      upper->color<0||upper->color>1)){out.reason="INVALID_UPPER_MATERIAL";return out;}
  auto pure=[&](int x,int y){const auto v=hsv.at<cv::Vec3b>(std::clamp(int(y*sy),0,hsv.rows-1),std::clamp(int(x*sx),0,hsv.cols-1));
    const int expected=upper?upper->at(x,y,color):color;
    return v[1]>=85&&v[2]>=45&&(expected==0?(v[0]<19||v[0]>164):(v[0]>=90&&v[0]<=140));};
  if(!lower_mask.empty()&&(lower_mask.type()!=CV_8UC1||lower_mask.size()!=mask.size()||!upper)){
    out.reason="INVALID_LAYER_MASKS";return out;
  }
  std::vector<V> p,normals;std::vector<double> heights,zs;
  std::vector<unsigned char> labels;
  for(const auto& s:samples){if(s.pixel.x<0||s.pixel.y<0||s.pixel.x>=mask.cols||s.pixel.y>=mask.rows||!s.point.allFinite()||!pure(s.pixel.x,s.pixel.y))continue;
    p.push_back({s.point.x(),s.point.y(),s.point.z()});heights.push_back(s.point.dot(up));zs.push_back(s.point.z());
    if(!lower_mask.empty())labels.push_back(lower_mask.at<uint8_t>(s.pixel)?0:1);
  }
  out.sampled=samples.size();out.valid=p.size();
  if(p.size()<150||p.size()<.70*samples.size()){out.reason="MATERIAL";return out;}
  const double z=q(zs,.5),height=q(heights,.985)-q(heights,.015);
  out.median_z=z;out.height=height;
  if(z<.9||z>4.||height<.54||height>.85){out.reason="RANGE_OR_HEIGHT";return out;}
  for(const auto& pl:measured.planes){if(pl.inliers.size()<40||!pl.normal.allFinite())continue;
    normals.push_back({pl.normal.x(),pl.normal.y(),pl.normal.z()});if(normals.size()==3)break;}
  out.planes=normals.size();
  if(normals.empty()){out.reason="NO_PLANES";return out;}
  // Validate rays both inside and outside the original instance, allowing only
  // actual closer surfaces to occlude a predicted layer. No cropped validation.
  const int pad=std::max(20,box.width/std::max(1,padding_divisor));
  const cv::Rect roi=(cv::Rect(box.x-pad,box.y-pad,box.width+2*pad,box.height+2*pad)&cv::Rect(0,0,mask.cols,mask.rows));
  const int step=std::max(1,int(std::ceil(std::sqrt(double(roi.area())/4000.))));
  std::vector<cv::Point2d> uv,norm;uv.reserve(4500);
  for(int y=roi.y;y<roi.y+roi.height;y+=step)for(int x=roi.x;x<roi.x+roi.width;x+=step)uv.emplace_back(x,y);
  out.rays=uv.size();
  if(uv.size()<100||uv.size()>5000||!budget()){out.reason="BUDGET_OR_RAYS";return out;}
  cv::undistortPoints(uv,norm,K,D);
  std::vector<Ray> rays;rays.reserve(uv.size());
  for(size_t i=0;i<uv.size();++i){int x=int(uv[i].x),y=int(uv[i].y);rays.push_back({{norm[i].x,norm[i].y,1.},depth(x,y),mask.at<uint8_t>(y,x)!=0,pure(x,y),x,y});}
  const auto project=[&](const Fit& fit,const Evidence& evidence,B130StackPreview& candidate){
    for(int j=0;j<2;++j){
      LocalCube c;c.edge=.35;c.inferred=true;c.size_status=CadSizeStatus::NOT_MEASURED;c.coverage=evidence.support;
      const auto v=optical(fit.c[j],fit.frame(j));c.center=Eigen::Vector3d(v[0],v[1],v[2]);
      for(int k=0;k<3;++k){auto a=fit.frame(j)[k];c.axes.col(k)=Eigen::Vector3d(a[0],a[1],a[2]);}
      std::vector<cv::Point3d> xyz;
      for(const auto& a:c.vertices()){
        if(!a.allFinite()||a.z()<=.15)return "PROJECTION";
        xyz.emplace_back(a.x(),a.y(),a.z());
      }
      std::vector<cv::Point2d> projected;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,projected);
      for(const auto& a:projected)
        if(!std::isfinite(a.x)||!std::isfinite(a.y)||a.x<roi.x+2||a.y<roi.y+2||
            a.x>=roi.x+roi.width-2||a.y>=roi.y+roi.height-2)return "PROJECTION_CLIPPED";
      const auto& b=evidence.pixel_box[j];
      if(b[2]<=b[0]||b[3]<=b[1])return "SUPPORT_BOX";
      candidate.boxes[j]={double(b[0]),double(b[1]),double(b[2]+1),double(b[3]+1)};
      candidate.cells.push_back(c);
    }
    return static_cast<const char*>(nullptr);
  };
  B130StackPreview selected;
  const auto sol=solveStack(p,normals,{up.x(),up.y(),up.z()},rays,budget,6,
    [&](const Fit& fit,const Evidence& evidence){
      if(!accept)return true;
      B130StackPreview candidate;
      candidate.evidence=evidence;
      if(project(fit,evidence,candidate)||!budget()||!accept(candidate))return false;
      selected=std::move(candidate);
      return true;
    },labels,observations,separate_yaw,measured_seed);
  out.evidence=sol.evidence;out.trials=sol.tried;out.reason=sol.reason;
  if(!sol.evidence.valid||!budget())return out;
  if(accept){
    out.cells=std::move(selected.cells);
    out.boxes=selected.boxes;
  }else if(const auto* reason=project(sol.fit,sol.evidence,out)){
    out.cells.clear();out.reason=reason;
  }
  if(!budget()){out.cells.clear();out.reason="BUDGET";}
  return out;
}
// A second input path: complete colour component, independent of YOLO mask
// admission, old partial fit, or successful upper layer. The new mask is
// never inserted into the detector output, measured tracker or action path.
template<class Depth,class Budget>
inline B130StackPreview b130MaterialStackPreview(const B130MaterialRegion& region,
    const cv::Mat& hsv,int width,int height,const cv::Mat& K,const cv::Mat& D,
    const Eigen::Vector3d& up,Depth depth,Budget budget,bool collect_evidence=false){
  B130StackPreview out;
  if(width<=0||height<=0||hsv.empty()||region.mask.size()!=hsv.size()||
      region.color<0||region.color>1||!up.allFinite()){
    out.reason="MATERIAL_INPUT";return out;
  }
  if(!budget()){out.reason="BUDGET_INPUT";return out;}
  const double sx=double(hsv.cols)/width,sy=double(hsv.rows)/height;
  cv::Mat mask,material,inner;
  cv::resize(region.mask,mask,{width,height},0.,0.,cv::INTER_NEAREST);
  cv::resize(b130PureMaterial(hsv,region.color),material,{width,height},0.,0.,cv::INTER_NEAREST);
  cv::bitwise_and(mask,material,inner);
  cv::erode(inner,inner,cv::getStructuringElement(cv::MORPH_RECT,{3,3}));
  const cv::Rect roi=cv::boundingRect(mask);
  if(roi.area()<=0){out.reason="MATERIAL_MASK";return out;}
  if(!budget()){out.reason="BUDGET_MASK";return out;}
  const int step=std::max(1,int(std::ceil(std::sqrt(roi.area()/1000.))));
  std::vector<cv::Point2d> uv,norm;std::vector<double> z;
  for(int y=roi.y;y<roi.y+roi.height;y+=step){
    for(int x=roi.x;x<roi.x+roi.width;x+=step){
      if(!inner.at<uint8_t>(y,x))continue;
      const double d=depth(x,y);
      if(!std::isfinite(d)||d<=.25||d>4.)continue;
      uv.emplace_back(x,y);z.push_back(d);
    }
  }
  out.sampled=z.size();
  if(!budget()){out.reason="BUDGET_SAMPLE";return out;}
  if(z.size()<150||z.size()>1600){out.reason="MATERIAL_POINTS";return out;}
  const double med=b130_stack::q(z,.5);
  out.median_z=med;
  if(med<.9||med>4.){out.reason="MATERIAL_RANGE";return out;}
  cv::undistortPoints(uv,norm,K,D);
  std::vector<PhysicalSample> samples;std::vector<Eigen::Vector3d> points;
  std::vector<double> heights;
  for(size_t i=0;i<z.size();++i){
    if(std::abs(z[i]-med)>.55||!std::isfinite(norm[i].x)||!std::isfinite(norm[i].y))continue;
    const Eigen::Vector3d p(norm[i].x*z[i],norm[i].y*z[i],z[i]);
    samples.push_back({cv::Point(int(uv[i].x),int(uv[i].y)),p});
    points.push_back(p);heights.push_back(p.dot(up));
  }
  out.valid=points.size();
  if(!budget()){out.reason="BUDGET_BACKPROJECT";return out;}
  if(points.size()<150){out.reason="MATERIAL_POINTS";return out;}
  const double span=b130_stack::q(heights,.985)-b130_stack::q(heights,.015);
  out.height=span;
  if(span<.54||span>.85){out.reason="MATERIAL_HEIGHT";return out;}
  // Use the repository's Eigen-backed RANSAC/PCA plane implementation.
  // No rectangular outline, edge intersection, or nominal missing points.
  MeasuredCuboid measured;
  measured.planes=extractPlanes(points,3,.013,std::max<size_t>(40,points.size()*7/100),96);
  measured.plane_count=measured.planes.size();
  out.planes=measured.planes.size();
  if(!budget()){out.reason="BUDGET_PLANES";return out;}
  if(measured.planes.empty()){out.reason="MATERIAL_PLANES";return out;}
  auto preview=b130StackPreview(samples,measured,up,mask,hsv,sx,sy,K,D,roi,region.color,depth,budget,2);
  if(collect_evidence&&preview.cells.size()==2){
    preview.evidence_samples=std::move(samples);preview.evidence_mask=std::move(mask);
  }
  return preview;
}
// A separate current observation: the nominal interface is ONLY a search
// window. A real RGB contrast line chooses the split; raw 3D points on its
// two sides supply the measured extents. No nominal corners enter this test.
struct B130LayerEvidence {
  b130_seam::Extent extent;
  b130_seam::Seam seam;
  int face_axis=-1,face_sign=0;
};
template<class Depth,class Budget>
inline std::array<B130LayerEvidence,2> b130MeasureLayerEvidence(
    const B130StackPreview& fit,const cv::Mat& raw,const cv::Mat& hsv,bool rgb,int color,
    const cv::Mat& K,const cv::Mat& D,Depth depth,Budget budget,bool band_step=false,
    const StackUpperMaterial* upper=nullptr){
  std::array<B130LayerEvidence,2> out{};
  if(fit.cells.size()!=2||fit.evidence_samples.size()<150||raw.type()!=CV_8UC3||
      hsv.empty()||hsv.type()!=CV_8UC3||raw.size()!=fit.evidence_mask.size()||
      fit.evidence_mask.type()!=CV_8UC1||!budget())return out;
  if(upper&&(upper->mask.type()!=CV_8UC1||upper->mask.size()!=raw.size()||
      upper->color<0||upper->color>1))return out;
  const auto& low=fit.cells[0];const auto& high=fit.cells[1];
  if(!low.center.allFinite()||!high.center.allFinite()||!low.axes.allFinite()||!high.axes.allFinite())return out;
  const double sx=double(hsv.cols)/raw.cols,sy=double(hsv.rows)/raw.rows;
  const auto pure=[&](int x,int y){
    const auto v=hsv.at<cv::Vec3b>(std::clamp(int(y*sy),0,hsv.rows-1),std::clamp(int(x*sx),0,hsv.cols-1));
    const int expected=upper?upper->at(x,y,color):color;
    return v[1]>=85&&v[2]>=45&&(expected==0?(v[0]<=18||v[0]>=165):(v[0]>=90&&v[0]<=140));
  };
  const auto lum=[&](int x,int y){const auto a=raw.at<cv::Vec3b>(y,x);return .299*a[rgb?0:2]+.587*a[1]+.114*a[rgb?2:0];};
  const auto point=[](const Eigen::Vector3d& a){return cv::Point3d(a.x(),a.y(),a.z());};
  for(int axis=0;axis<2;++axis)for(int sign:{-1,1}){
    if(!budget())return out;
    const Eigen::Vector3d normal=sign*low.axes.col(axis);
    const Eigen::Vector3d face=low.center+.175*normal;
    if(normal.dot(face)>=0.)continue;
    const Eigen::Vector3d mid=face+.175*low.axes.col(2);
    const Eigen::Vector3d along=low.axes.col(1-axis);
    std::vector<cv::Point3d> xyz{point(mid-.175*along),point(mid+.175*along),point(low.center),point(high.center)};
    std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
    if(uv.size()!=4||!std::all_of(uv.begin(),uv.end(),[](const auto& p){return std::isfinite(p.x)&&std::isfinite(p.y);}))continue;
    const cv::Point2d line=uv[1]-uv[0];const double len=cv::norm(line);
    if(len<40.||len>2.*(raw.cols+raw.rows))continue;
    const cv::Point2d n(-line.y/len,line.x/len);
    b130_seam::Profile profile{};
    for(int k=0;k<b130_seam::offsets;++k)for(int i=0;i<b130_seam::stations;++i){
      const cv::Point2d p=uv[0]+line*(.15+.70*i/(b130_seam::stations-1))+n*double(k-12);
      if(p.x<0.||p.y<0.||p.x>=raw.cols-1||p.y>=raw.rows-1)continue;
      const int x=int(p.x),y=int(p.y),xx=cvRound(p.x),yy=cvRound(p.y);
      const double dx=p.x-x,dy=p.y-y;
      const double l=(1.-dy)*((1.-dx)*lum(x,y)+dx*lum(x+1,y))+dy*((1.-dx)*lum(x,y+1)+dx*lum(x+1,y+1));
      const double z=depth(xx,yy);
      const bool valid=std::isfinite(z)&&z>.25&&z<=4.&&
        std::min(std::abs(z-low.center.z()),std::abs(z-high.center.z()))<=.35&&
        fit.evidence_mask.at<uint8_t>(yy,xx)!=0&&pure(xx,yy);
      profile[k][i]={l,valid};
    }
    auto seam=b130_seam::findSeam(profile);
    if(!seam.valid&&band_step&&low.center.z()>=1.5&&budget())
      seam=b130_seam::findBandStep(profile);
    if(!seam.valid)continue;
    const double sides[2]={(uv[2]-uv[0]).dot(n)-seam.offset,(uv[3]-uv[0]).dot(n)-seam.offset};
    if(sides[0]*sides[1]>=0.)continue;
    for(int j=0;j<2;++j){
      if(!budget())return out;
      const auto& c=fit.cells[j];
      int face_axis=axis,face_sign=sign;
      if(j==1){
        const Eigen::Vector3d alignment=c.axes.transpose()*normal;
        face_axis=std::abs(alignment[0])>=std::abs(alignment[1])?0:1;
        face_sign=alignment[face_axis]>=0.?1:-1;
        const Eigen::Vector3d upper_normal=face_sign*c.axes.col(face_axis);
        if(upper_normal.dot(normal)<.94||upper_normal.dot(c.center)+.175>=0.)continue;
      }
      std::vector<std::array<double,2>> points;points.reserve(fit.evidence_samples.size()/2);
      for(const auto& sample:fit.evidence_samples){
        const cv::Point2d pixel(sample.pixel.x,sample.pixel.y);
        if(((pixel-uv[0]).dot(n)-seam.offset)*sides[j]<=0.)continue;
        const Eigen::Vector3d v=c.axes.transpose()*(sample.point-c.center);
        // Broad 500mm search window, not clipping to a 350mm nominal edge.
        // The actual sample quantiles determine both extents.
        if(!v.allFinite()||std::abs(v[face_axis]-face_sign*.175)>=.035||
          std::abs(v[1-face_axis])>=.25||std::abs(v[2])>=.25)continue;
        points.push_back({v[1-face_axis],v[2]});
      }
      const auto e=b130_seam::extent(points);
      const auto& old=out[j];
      if((e.valid&&!old.extent.valid)||
          (e.valid==old.extent.valid&&(!old.seam.valid||seam.hits>old.seam.hits||
           (seam.hits==old.seam.hits&&seam.strength>old.seam.strength)))){
        out[j]={e,seam,axis,sign};
      }
    }
    if(out[0].extent.valid&&out[1].extent.valid)return out;
  }
  return out;
}
} // namespace nvwa

namespace nvwa {
// Draw only in the existing lower RGB-D geometry panel, after cross-ROI
// deduplication. Dotted CAD edges remain nominal, not measured edges.
template<class Depth>
inline size_t b130DrawStackWire(const LocalCube& c,cv::Mat& img,const cv::Mat& K,const cv::Mat& D,
    double sx,double sy,Depth depth){
  if(img.empty()||!c.inferred||!(sx>0.&&sy>0.))return 0;
  const auto vs=c.vertices();std::vector<cv::Point3d> xyz;for(const auto& v:vs){if(!v.allFinite()||v.z()<=.15)return 0;xyz.emplace_back(v.x(),v.y(),v.z());}
  std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);if(uv.size()!=8)return 0;
  for(const auto& p:uv)if(!std::isfinite(p.x)||!std::isfinite(p.y))return 0;
  const int faces[6][4]={{0,1,2,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
  size_t segments=0;
  bool drawn[8][8]{};const cv::Scalar col(110,215,255);
  for(const auto& f:faces){const Eigen::Vector3d fc=(vs[f[0]]+vs[f[1]]+vs[f[2]]+vs[f[3]])*.25;if((fc-c.center).dot(fc)>=0.)continue;
    for(int k=0;k<4;++k){const int i=f[k],j=f[(k+1)%4];if(drawn[i][j])continue;drawn[i][j]=drawn[j][i]=true;
      const cv::Point2d a(uv[i].x*sx,uv[i].y*sy),b(uv[j].x*sx,uv[j].y*sy);const double len=cv::norm(b-a);if(len<1.||len>2.*(img.cols+img.rows))continue;
      for(double u=0.;u<len;u+=9.){const double l=u/len,h=std::min(u+4.,len)/len,t=(l+h)*.5;const auto p=uv[i]+(uv[j]-uv[i])*t;const double z=1./((1.-t)/vs[i].z()+t/vs[j].z());const double obs=depth(cvRound(p.x),cvRound(p.y));if(std::isfinite(obs)&&obs>.25&&obs<z-std::max(.035,2.5*std::clamp(.0032*z*z,.006,.024)))continue;
        const auto aa=a+(b-a)*l,bb=a+(b-a)*h;cv::Point p0(cvRound(aa.x),cvRound(aa.y)),p1(cvRound(bb.x),cvRound(bb.y));if(cv::clipLine(img.size(),p0,p1)){cv::line(img,p0,p1,col,1,cv::LINE_AA);++segments;}}
    }
  }
  return segments;
}
} // namespace nvwa
