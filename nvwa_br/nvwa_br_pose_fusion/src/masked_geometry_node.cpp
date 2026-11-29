#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_common/seg_mask_wire.hpp>
#include <nvwa_common/masked_geometry.hpp>
#include <chrono>
#include <cstring>
#include <set>
#include <map>
#include <memory>

using Array=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
using Pose=nvwa_interfaces::msg::CuboidPose;
using Depth=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;

// A separate opt-in diagnostic consumer. One optical camera per instance.
// The existing br_pose_fusion output is not changed or republished as authority.
class MaskedGeometryNode final:public rclcpp::Node {
  struct Batch{
    std_msgs::msg::Header header;
    size_t expected=0;
    std::map<size_t,Pose::ConstSharedPtr> poses;
    std::optional<std::vector<nvwa::SegInstance>> seg;
    Depth::ConstSharedPtr depth;
    Info::ConstSharedPtr info;
  };
public:
  MaskedGeometryNode():Node("br_masked_geometry"){
    frame_=declare_parameter<std::string>("optical_frame","");
    grid_=declare_parameter<std::string>("pixel_grid","");
    const auto names=declare_parameter<std::vector<std::string>>("seg_class_names",std::vector<std::string>{});
    const auto map=declare_parameter<std::vector<int64_t>>("seg_to_pose",std::vector<int64_t>{});
    const auto pose=declare_parameter<std::string>("pose_topic","/br/vision/cuboid_poses");
    const auto seg=declare_parameter<std::string>("seg_topic","/br/diagnostics/seg_frame");
    const auto depth=declare_parameter<std::string>("depth_topic","");
    const auto info=declare_parameter<std::string>("info_topic","");
    const auto output=declare_parameter<std::string>("output_topic","/br/diagnostics/masked_geometry");
    const auto ttl=declare_parameter<double>("ttl_s",.35);
    scale_=declare_parameter<double>("depth_scale_16uc1_m",.001);
    const auto local=[](const std::string& s){return s.rfind("/br/",0)==0;};
    if(!declare_parameter<bool>("verified_same_pixel_grid",false)||frame_.empty()||grid_.empty()||
       names.empty()||names.size()>128||names.size()!=map.size()||
       std::set<std::string>(names.begin(),names.end()).size()!=names.size()||
       std::any_of(names.begin(),names.end(),[](const auto& s){return s.empty();})||
       !local(pose)||!local(seg)||!local(depth)||!local(info)||output.rfind("/br/diagnostics/",0)!=0||
       std::set<std::string>{pose,seg,depth,info,output}.size()!=5||
       !(ttl>0&&ttl<=1)||!std::isfinite(scale_)||scale_<=0)
      throw std::invalid_argument("Explicit verified grid and actual ordered class mapping required");
    for(auto v:map){if(v< -1||v>2)throw std::invalid_argument("Invalid class mapping");mapping_.push_back(int(v));}
    names_=names;ttl_=int64_t(ttl*1e9);
    pub_=create_publisher<Array>(output,10);
    psub_=create_subscription<Pose>(pose,10,[this](Pose::ConstSharedPtr m){onPose(m);});
    ssub_=create_subscription<Array>(seg,10,[this](Array::ConstSharedPtr m){onSeg(*m);});
    dsub_=create_subscription<Depth>(depth,rclcpp::SensorDataQoS(),[this](Depth::ConstSharedPtr m){
      auto* b=batch(m->header);if(!b)return;
      if(b->depth){invalidate(m->header,"DUPLICATE_DEPTH");return;}
      b->depth=m;process(stamp(m->header));});
    isub_=create_subscription<Info>(info,rclcpp::SensorDataQoS(),[this](Info::ConstSharedPtr m){
      auto* b=batch(m->header);if(!b)return;
      if(b->info){invalidate(m->header,"DUPLICATE_INFO");return;}
      b->info=m;process(stamp(m->header));});
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{tick();});
  }
private:
  static int64_t stamp(const std_msgs::msg::Header& h){
    if(h.stamp.sec<0||h.stamp.nanosec>=1000000000u)return 0;
    return int64_t(h.stamp.sec)*1000000000LL+h.stamp.nanosec;
  }
  bool fresh(int64_t s)const{const auto n=now().nanoseconds();return s>0&&n>=s&&n-s<ttl_;}
  static void add(Status& s,const std::string& k,const std::string& v){
    diagnostic_msgs::msg::KeyValue a;a.key=k;a.value=v;s.values.push_back(std::move(a));
  }
  void emit(const std_msgs::msg::Header& h,const std::string& why,std::vector<Status> candidates={}){
    Array out;out.header=h;Status s;s.name="masked_geometry/frame";s.hardware_id=frame_;
    s.level=candidates.empty()?Status::WARN:Status::OK;s.message=why;
    add(s,"diagnostic_only","true");add(s,"count",std::to_string(candidates.size()));
    out.status.push_back(std::move(s));
    for(auto& c:candidates)out.status.push_back(std::move(c));
    pub_->publish(out);live_=!candidates.empty();last_header_=h;
  }
  void invalidate(const std_msgs::msg::Header& h,const std::string& reason){
    const auto s=stamp(h);
    if(s>0&&s<=now().nanoseconds())barrier_=std::max(barrier_,s);
    for(auto i=batches_.begin();i!=batches_.end();)
      if(i->first<=barrier_)i=batches_.erase(i);else ++i;
    emit(h,reason);
  }
  Batch* batch(const std_msgs::msg::Header& h){
    if(h.frame_id!=frame_)return nullptr;
    const auto s=stamp(h);
    if(s<=barrier_||!fresh(s))return nullptr;
    auto it=batches_.find(s);
    if(it!=batches_.end())return &it->second;
    if(batches_.size()>=8){const auto oldest=batches_.begin()->second.header;invalidate(oldest,"FRAME_CACHE_CAPACITY");}
    if(s<=barrier_)return nullptr;
    auto& b=batches_[s];b.header=h;return &b;
  }
  static std::map<std::string,std::string> fields(const Status& s){
    std::map<std::string,std::string> out;
    for(const auto& v:s.values)if(!out.emplace(v.key,v.value).second)throw std::runtime_error("Duplicate field");
    return out;
  }
  static size_t integer(const std::string& s){auto v=nvwa::segUnsigned(s);if(!v)throw std::runtime_error("Invalid integer");return *v;}
  static float real(const std::string& s){size_t pos=0;const float x=std::stof(s,&pos);if(pos!=s.size()||!std::isfinite(x))throw std::runtime_error("Invalid real");return x;}
  void onSeg(const Array& m){
    if(m.header.frame_id!=frame_)return;
    if(m.status.empty()||m.status[0].name!="seg/frame"||m.status[0].hardware_id!=frame_||
       m.status[0].message!="SEG_CANDIDATES"||m.status[0].level!=Status::OK){
      invalidate(m.header,"SEG_UNAVAILABLE");return;
    }
    auto* b=batch(m.header);if(!b)return;
    try{
      if(b->seg)throw std::runtime_error("Duplicate Seg frame");
      const auto f=fields(m.status[0]);
      if(f.at("diagnostic_only")!="true"||f.at("pixel_grid")!=grid_)throw std::runtime_error("Grid mismatch");
      const auto w=integer(f.at("width")),h=integer(f.at("height")),n=integer(f.at("count"));
      if(!w||!h||w>4096||h>4096||!n||n>32||m.status.size()!=n+1||n*w*h>64000000)
        throw std::runtime_error("Mask budget");
      std::vector<nvwa::SegInstance> instances;size_t bytes=0;
      for(size_t i=0;i<n;++i){
        const auto& s=m.status[i+1];
        if(s.name!="seg/instance/"+std::to_string(i)||s.hardware_id!=frame_||
           s.level!=Status::OK||s.message!="MASK_CANDIDATE")throw std::runtime_error("Invalid instance");
        const auto f2=fields(s);const auto cls=integer(f2.at("class_id"));
        if(cls>=names_.size()||f2.at("class_name")!=names_[cls])throw std::runtime_error("Class manifest mismatch");
        nvwa::SegInstance inst;inst.box.class_id=int(cls);inst.box.score=real(f2.at("confidence"));
        inst.box.x1=real(f2.at("x1"));inst.box.y1=real(f2.at("y1"));
        inst.box.x2=real(f2.at("x2"));inst.box.y2=real(f2.at("y2"));
        const auto& runs=f2.at("mask_runs");bytes+=runs.size();
        if(bytes>1048576||!(inst.box.score>0&&inst.box.score<=1))throw std::runtime_error("Invalid mask metadata");
        auto mask=nvwa::decodeMaskRuns(runs,w*h);
        if(!mask)throw std::runtime_error("Invalid RLE");
        inst.mask=std::move(*mask);
        if(!nvwa::maskInsideBox(inst,int(w),int(h)))throw std::runtime_error("Mask outside box");
        instances.push_back(std::move(inst));
      }
      // Save dimensions independently, including equal-area different-shaped grids.
      seg_dims_[stamp(m.header)]={w,h};b->seg=std::move(instances);
    }catch(const std::exception&){invalidate(m.header,"INVALID_SEG_FRAME");return;}
    process(stamp(m.header));
  }
  void onPose(Pose::ConstSharedPtr m){
    if(m->header.frame_id!=frame_)return;
    if(!m->pose_valid||!m->frame_detection_count||m->frame_detection_count>32||
       m->detection_index>=m->frame_detection_count||m->class_id>2){
      invalidate(m->header,"POSE_UNAVAILABLE_OR_INCOMPLETE");return;
    }
    auto* b=batch(m->header);if(!b)return;
    if((b->expected&&b->expected!=m->frame_detection_count)||b->poses.count(m->detection_index)){
      invalidate(m->header,"POSE_COUNT_OR_INDEX_MISMATCH");return;
    }
    b->expected=m->frame_detection_count;b->poses[m->detection_index]=m;process(stamp(m->header));
  }
  std::optional<nvwa::DepthFrame> decode(const Depth& d){
    const size_t bytes=d.encoding=="32FC1"?4:d.encoding=="16UC1"?2:0;
    if(!bytes||d.is_bigendian||!d.width||!d.height||d.width>4096||d.height>4096||
       d.step<size_t(d.width)*bytes||d.data.size()<size_t(d.step)*d.height)return std::nullopt;
    nvwa::DepthFrame result;result.width=d.width;result.height=d.height;
    result.meters.resize(size_t(d.width)*d.height);
    for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x){
      const auto* p=d.data.data()+y*d.step+x*bytes;float z;
      if(bytes==4)std::memcpy(&z,p,4);else{uint16_t u;std::memcpy(&u,p,2);z=float(u)*scale_;}
      result.meters[y*d.width+x]=z;
    }
    return result;
  }
  void process(int64_t s){
    auto it=batches_.find(s);if(it==batches_.end())return;
    auto& b=it->second;
    if(!b.expected||b.poses.size()!=b.expected||!b.seg||!b.depth||!b.info)return;
    const auto h=b.header;
    try{
      const auto dims=seg_dims_.at(s);const auto& c=*b.info;
      if(!fresh(s)||c.width!=dims.first||c.height!=dims.second||
         b.depth->width!=c.width||b.depth->height!=c.height||
         (c.distortion_model!="plumb_bob"&&c.distortion_model!="rational_polynomial")||
         !std::all_of(c.d.begin(),c.d.end(),[](double d){return std::isfinite(d)&&std::abs(d)<1e-9;}))
        throw std::runtime_error("Invalid rectified calibration");
      nvwa::CameraIntrinsics K{c.k[0],c.k[4],c.k[2],c.k[5]};
      if(!K.valid()||c.k[1]!=0||c.k[3]!=0||c.k[6]!=0||c.k[7]!=0||c.k[8]!=1)
        throw std::runtime_error("Invalid camera matrix");
      auto raw=decode(*b.depth);if(!raw)throw std::runtime_error("Invalid depth");
      nvwa::PixelAcquisition acq{frame_,s,int(c.width),int(c.height),grid_};
      std::vector<nvwa::PoseBox> boxes;
      for(const auto& kv:b.poses){
        const auto& p=*kv.second;
        if(!p.rectified_evidence||!std::isfinite(p.detection_confidence)||
           p.detection_confidence<.5f||p.detection_confidence>1.f||
           p.rectified_intrinsics!=std::array<double,4>{K.fx,K.fy,K.cx,K.cy})
          throw std::runtime_error("Pose calibration mismatch");
        nvwa::PoseBox box;box.class_id=p.class_id;box.score=p.detection_confidence;
        box.x1=p.bbox.x_offset;box.y1=p.bbox.y_offset;
        box.x2=double(p.bbox.x_offset)+p.bbox.width;box.y2=double(p.bbox.y_offset)+p.bbox.height;
        boxes.push_back(box);
      }
      auto match=nvwa::associatePoseSeg(acq,acq,boxes,*b.seg,mapping_);
      std::vector<Status> accepted;
      for(const auto& pair:match.pairs){
        const auto& p=*b.poses.at(pair.first);
        const auto& q=p.pose.pose.orientation;Eigen::Quaterniond quat(q.w,q.x,q.y,q.z);
        if(!quat.coeffs().allFinite()||std::abs(quat.norm()-1)>.001)continue;
        Eigen::Isometry3d seed=Eigen::Isometry3d::Identity();seed.linear()=quat.normalized().toRotationMatrix();
        const auto& t=p.pose.pose.position;seed.translation()=Eigen::Vector3d(t.x,t.y,t.z);
        const auto evidence=nvwa::recheckMaskedGeometry(acq,acq,b.seg->at(pair.second).mask,*raw,K,seed,p.class_id==2?.20:.35);
        if(evidence.reason!="MASKED_CORNER_CANDIDATE")continue;
        Status a;a.name="masked_geometry/candidate/"+std::to_string(pair.first);
        a.hardware_id=frame_;a.level=Status::OK;a.message=evidence.reason;
        add(a,"pose_detection_index",std::to_string(p.detection_index));
        add(a,"seg_instance_index",std::to_string(pair.second));
        add(a,"raw_surface_coverage",std::to_string(evidence.raw_surface.coverage));
        add(a,"raw_occlusion",std::to_string(evidence.raw_surface.occlusion));
        add(a,"mask_depth_valid",std::to_string(evidence.mask_depth_valid));
        add(a,"color_axis_verified","false");
        for(size_t k=0;k<8;++k)if(evidence.fitted.corners[k]){
          const auto& v=*evidence.fitted.corners[k];const auto key="corner_"+std::to_string(k);
          add(a,key+"_x",std::to_string(v.x()));add(a,key+"_y",std::to_string(v.y()));add(a,key+"_z",std::to_string(v.z()));
        }
        accepted.push_back(std::move(a));
      }
      if(!fresh(s)){invalidate(h,"JOINT_RESULT_EXPIRED");return;}
      const auto reason=accepted.empty()?(match.pairs.empty()?match.reason:"NO_MASKED_CORNER_SUPPORT"):"MASKED_GEOMETRY_CANDIDATES";
      invalidateCache(s);emit(h,reason,std::move(accepted));
    }catch(const std::exception&){invalidate(h,"JOINT_INPUT_INVALID");}
  }
  void invalidateCache(int64_t s){
    barrier_=std::max(barrier_,s);
    for(auto i=batches_.begin();i!=batches_.end();)if(i->first<=barrier_)i=batches_.erase(i);else ++i;
    for(auto i=seg_dims_.begin();i!=seg_dims_.end();)if(i->first<=barrier_)i=seg_dims_.erase(i);else ++i;
  }
  void tick(){
    if(live_&&!fresh(stamp(last_header_)))invalidate(last_header_,"JOINT_EXPIRED");
    while(!batches_.empty()&&!fresh(batches_.begin()->first)){
      const auto h=batches_.begin()->second.header;invalidateCache(batches_.begin()->first);emit(h,"INCOMPLETE_ACQUISITION");
    }
    for(auto i=seg_dims_.begin();i!=seg_dims_.end();)if(!batches_.count(i->first))i=seg_dims_.erase(i);else ++i;
  }
  std::string frame_,grid_;std::vector<std::string> names_;std::vector<int> mapping_;
  double scale_;int64_t ttl_=0,barrier_=0;bool live_=false;std_msgs::msg::Header last_header_;
  std::map<int64_t,Batch> batches_;std::map<int64_t,std::pair<size_t,size_t>> seg_dims_;
  rclcpp::Publisher<Array>::SharedPtr pub_;
  rclcpp::Subscription<Pose>::SharedPtr psub_;rclcpp::Subscription<Array>::SharedPtr ssub_;
  rclcpp::Subscription<Depth>::SharedPtr dsub_;rclcpp::Subscription<Info>::SharedPtr isub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<MaskedGeometryNode>());}
  catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_masked_geometry"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
