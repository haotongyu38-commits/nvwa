// Offline RGB-D material path only. No inference, temporal state or deadline.
// Usage: b131_seam_ab <extracted-session>/frames [...]
#include <nvwa_common/b130_stack_preview.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace fs=std::filesystem;
struct Frame {
  cv::Mat rgb,depth,K=cv::Mat::zeros(3,3,CV_64F),D;
  Eigen::Vector3d up=Eigen::Vector3d::Zero();
  int sequence=-1;
  bool load(const fs::path& path){
    std::ifstream meta(path/"meta.txt");
    bool gravity=false;
    std::string line;
    while(std::getline(meta,line)){
      std::istringstream row(line);
      std::string key;row>>key;
      if(key=="sequence")row>>sequence;
      if(key=="gravity")row>>gravity>>up[0]>>up[1]>>up[2];
      if(key=="K")for(int i=0;i<9;++i)if(!(row>>K.ptr<double>()[i]))return false;
      if(key=="D"){
        std::vector<double> values;double v;
        while(row>>v)values.push_back(v);
        if(values.size()!=5)return false;
        D=cv::Mat(values,true);
      }
      if(key=="rgb"||key=="depth"){
        int w,h,step,big;std::string encoding;
        const bool color=key=="rgb";
        if(!(row>>w>>h>>step>>std::quoted(encoding)>>big)||big||
           w<=0||h<=0||w>4096||h>4096||step!=w*(color?3:2)||
           encoding!=(color?"rgb8":"16UC1"))return false;
        auto& m=color?rgb:depth;
        m.create(h,w,color?CV_8UC3:CV_16UC1);
        if(!std::ifstream(path/(key+".bin"),std::ios::binary).read(
             reinterpret_cast<char*>(m.data),size_t(h)*step))return false;
      }
    }
    return sequence>=0&&gravity&&up.allFinite()&&std::abs(up.norm()-1.)<1e-5&&
      !rgb.empty()&&depth.size()==rgb.size()&&K.at<double>(0,0)>0&&K.at<double>(1,1)>0&&
      cv::checkRange(K)&&!D.empty()&&cv::checkRange(D);
  }
};
int main(int argc,char** argv){
  if(argc<2)return 2;
  cv::setNumThreads(1);
  bool failed=false;
  for(int i=1;i<argc;++i){
    int frames=0,regions=0,old_hits=0,new_hits=0,gained=0,lost=0;
    for(const auto& dir:fs::directory_iterator(argv[i])){
      if(!fs::exists(dir.path()/"COMPLETE"))continue;
      Frame f;
      if(!f.load(dir.path())){
        std::cerr<<"Unsupported or incomplete sample "<<dir.path()<<"\n";failed=true;continue;
      }
      ++frames;
      cv::Mat small,hsv;
      const int sw=std::min(640,f.rgb.cols);
      cv::resize(f.rgb,small,{sw,std::max(1,cvRound(double(sw)*f.rgb.rows/f.rgb.cols))},0.,0.,cv::INTER_AREA);
      cv::cvtColor(small,hsv,cv::COLOR_RGB2HSV);
      const auto depth=[&](int x,int y){return f.depth.at<uint16_t>(y,x)*.001;};
      const auto budget=[](){return true;};
      for(int color=0;color<=1;++color){
        auto candidates=nvwa::b130MaterialRegions(hsv,color,{},color==1);
        if(color==1&&candidates.empty())candidates=nvwa::b130MaterialRegions(hsv,color);
        for(const auto& candidate:candidates){
          auto fit=nvwa::b130MaterialStackPreview(candidate,hsv,f.rgb.cols,f.rgb.rows,
            f.K,f.D,f.up,depth,budget,true);
          if(fit.cells.size()!=2)continue;
          ++regions;
          const auto both=[&](bool enable){
            auto e=nvwa::b130MeasureLayerEvidence(fit,f.rgb,hsv,true,color,f.K,f.D,depth,budget,enable);
            return e[0].extent.valid&&e[1].extent.valid&&e[0].face_axis==e[1].face_axis&&
              e[0].face_sign==e[1].face_sign;
          };
          const bool old=both(false),now=both(true);
          old_hits+=old;new_hits+=now;gained+=now&&!old;lost+=old&&!now;
          std::cout<<"sequence="<<f.sequence<<" color="<<color<<" before="<<old<<" after="<<now<<"\n";
        }
      }
    }
    std::cout<<argv[i]<<" frames="<<frames<<" regions="<<regions<<" before="<<old_hits
      <<" after="<<new_hits<<" gained="<<gained<<" lost="<<lost<<"\n";
    if(!frames)failed=true;
  }
  return failed?1:0;
}
