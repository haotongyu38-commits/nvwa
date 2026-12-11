#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>
namespace nvwa::b130_pnp {
struct Solid { Eigen::Vector3d center=Eigen::Vector3d::Zero(); Eigen::Matrix3d axes=Eigen::Matrix3d::Identity(); double edge=0.; };
struct DepthEvidence { bool valid=false,span=false,partial=false; size_t count=0,hits=0; double support=0.,foreign=0.,free=0.,rms=0.,width=0.,height=0.; };
inline double band(double z){return std::clamp(.0032*z*z,.006,.024);}
inline double quantile(std::vector<double>& v,double q){if(v.empty())return 0.;const size_t i=size_t(q*(v.size()-1));std::nth_element(v.begin(),v.begin()+i,v.end());return v[i];}
inline bool proper(const Solid& c){return c.center.allFinite()&&c.axes.allFinite()&&c.center.z()>.25&&c.center.z()<4.5&&
 (std::abs(c.edge-.35)<1e-6||std::abs(c.edge-.20)<1e-6)&&c.axes.determinant()>.999&&
 (c.axes.transpose()*c.axes-Eigen::Matrix3d::Identity()).norm()<.001;}
// Ray parameter is optical Z, not Euclidean range. Record the entry face.
inline bool entry(const Eigen::Vector3d& o,const Eigen::Vector3d& r,double h,double& lo,int& axis,int& sign){
 lo=0.;double hi=std::numeric_limits<double>::infinity();axis=-1;sign=0;
 for(int k=0;k<3;++k){if(std::abs(r[k])<1e-10){if(std::abs(o[k])>h)return false;continue;}
 double a=(-h-o[k])/r[k],b=(h-o[k])/r[k];int s=-1;if(a>b){std::swap(a,b);s=1;}
 if(a>lo){lo=a;axis=k;sign=s;}hi=std::min(hi,b);if(lo>hi)return false;}
 return axis>=0&&lo>.15;
}
inline DepthEvidence evaluate(const Solid& c,const std::vector<Eigen::Vector3d>& cloud){
 DepthEvidence e;if(!proper(c))return e;const double h=c.edge*.5,b=band(c.center.z()),tol=std::max(.020,2*b);
 const Eigen::Vector3d o=-c.axes.transpose()*c.center;size_t foreign=0,free=0;double sum=0.;
 std::array<std::vector<double>,6> x,y;
 for(const auto& p:cloud){if(!p.allFinite()||p.z()<=.15)continue;++e.count;
 const Eigen::Vector3d v=c.axes.transpose()*(p-c.center),r=c.axes.transpose()*(p/p.z());
 if(v.cwiseAbs().maxCoeff()<h-b)++foreign;
 double z;int k,s;if(!entry(o,r,h,z,k,s))continue;
 if(p.z()>z+tol)++free;
 if(std::abs(p.z()-z)>tol||std::abs(v[k]-s*h)>b)continue;
 ++e.hits;sum+=(p.z()-z)*(p.z()-z);const int f=2*k+(s>0);x[f].push_back(v[(k+1)%3]);y[f].push_back(v[(k+2)%3]);}
 if(!e.count)return e;e.support=double(e.hits)/e.count;e.foreign=double(foreign)/e.count;e.free=double(free)/e.count;
 e.rms=e.hits?std::sqrt(sum/e.hits):0.;
 for(int f=0;f<6;++f)if(x[f].size()>=60){const double w=quantile(x[f],.98)-quantile(x[f],.02),hgt=quantile(y[f],.98)-quantile(y[f],.02);
 if(w*hgt>e.width*e.height){e.width=w;e.height=hgt;}
 if(w>=.78*c.edge&&hgt>=.78*c.edge&&w<=1.12*c.edge&&hgt<=1.12*c.edge){e.span=true;e.width=w;e.height=hgt;break;}}
 e.valid=e.count>=80&&e.support>=.78&&e.foreign<=.05&&e.free<=.08;
 e.partial=e.count>=80&&e.span&&e.support>=.60&&e.foreign<=.10&&e.free<=.10;return e;
}
// Adjust only translation using current observed entry-face residuals.
// Unobserved axes stay fixed; no arbitrary reordering or fabricated points.
inline Solid correct(const Solid& seed,const std::vector<Eigen::Vector3d>& cloud){
 Solid c=seed;if(!proper(c))return c;
 for(int iter=0;iter<2;++iter){std::array<std::vector<double>,3> residuals;const double h=c.edge*.5;
 const Eigen::Vector3d o=-c.axes.transpose()*c.center;
 for(const auto& p:cloud){if(!p.allFinite()||p.z()<=.15)continue;double z;int k,s;
 const Eigen::Vector3d r=c.axes.transpose()*(p/p.z()),v=c.axes.transpose()*(p-c.center);
 if(entry(o,r,h,z,k,s)&&std::abs(p.z()-z)<.15&&std::abs(v[k]-s*h)<.10)residuals[k].push_back(v[k]-s*h);}
 Eigen::Vector3d delta=Eigen::Vector3d::Zero();for(int k=0;k<3;++k)if(residuals[k].size()>=30)delta[k]=quantile(residuals[k],.5);
 const Eigen::Vector3d next=c.center+c.axes*delta;if((next-seed.center).norm()>.08)break;c.center=next;
 }return c;
}
// Anchor a PnP hypothesis to an independently fitted current visible plane.
// The normal is oriented towards the camera and the offset obeys n.p+d=0.
// Only actual plane inliers determine the in-plane extent/midpoint; no quad.
inline Solid anchor(const Solid& seed,Eigen::Vector3d n,double d,const std::vector<Eigen::Vector3d>& face,double turn=0.){
 Solid c=seed;if(!proper(c)||!n.allFinite()||!std::isfinite(d)||n.norm()<.9||face.size()<60)return c;
 const double nn=n.norm();n/=nn;d/=nn;if(d<0.){n=-n;d=-d;} // camera origin is outside front face
 Eigen::Index k=0;(seed.axes.transpose()*n).cwiseAbs().maxCoeff(&k);const double sign=seed.axes.col(k).dot(n)>0.?1.:-1.;
 const Eigen::Vector3d from=sign*seed.axes.col(k);
 if(from.dot(n)<.80)return c;
 c.axes=Eigen::AngleAxisd(turn,n).toRotationMatrix()*Eigen::Quaterniond::FromTwoVectors(from,n).toRotationMatrix()*seed.axes;
 const double h=c.edge*.5;
 c.center+=n*(-d-h-n.dot(c.center));
 for(int j=0;j<3;++j)if(j!=k){std::vector<double> vals;vals.reserve(face.size());for(const auto& p:face)if(p.allFinite())vals.push_back(c.axes.col(j).dot(p));
 if(vals.size()<60)continue;const double lo=quantile(vals,.02),hi=quantile(vals,.98),span=hi-lo;
 if(span>=.72*c.edge&&span<=1.15*c.edge)c.center+=c.axes.col(j)*((lo+hi)*.5-c.axes.col(j).dot(c.center));}
 if((c.center-seed.center).norm()>.16)return seed;
 return c;
}
// Draw-only duplicate gate: overlap alone is not identity (stack layers,
// occluding objects). Require comparable extents and compatible depth.
inline bool sameDraw(const std::array<double,4>& a,const std::array<double,4>& b,double za,double zb){
 if(!std::isfinite(za)||!std::isfinite(zb)||za<=0.||zb<=0.||std::abs(za-zb)>.075)return false;
 for(int i=0;i<4;++i)if(!std::isfinite(a[i])||!std::isfinite(b[i]))return false;
 const double aa=(a[2]-a[0])*(a[3]-a[1]),bb=(b[2]-b[0])*(b[3]-b[1]);
 if(a[2]<=a[0]||a[3]<=a[1]||b[2]<=b[0]||b[3]<=b[1]||std::min(aa,bb)<.65*std::max(aa,bb))return false;
 const double i=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
 return i/std::min(aa,bb)>=.85&&i/(aa+bb-i)>=.65;
}
} // namespace nvwa::b130_pnp
