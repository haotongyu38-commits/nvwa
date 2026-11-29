#pragma once
#include <ft2build.h>
#include FT_FREETYPE_H
#include <opencv2/core.hpp>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
namespace b54 {
class ChineseText {
  FT_Library lib_=nullptr;FT_Face face_=nullptr;
  struct Glyph {int w=0,h=0,left=0,top=0,advance=0;std::vector<unsigned char> alpha;};
  std::map<std::pair<int,uint32_t>,Glyph> cache_;
  static uint32_t next(const std::string& s,size_t& i){
    uint32_t c=static_cast<unsigned char>(s[i++]);if(c<128)return c;
    int n=(c&0xe0)==0xc0?1:(c&0xf0)==0xe0?2:(c&0xf8)==0xf0?3:0;
    if(!n)return 0xfffd;c&=(1u<<(6-n))-1;
    while(n--){if(i>=s.size())return 0xfffd;auto q=static_cast<unsigned char>(s[i++]);if((q&0xc0)!=0x80)return 0xfffd;c=(c<<6)|(q&63);}
    return c;
  }
  const Glyph& glyph(int size,uint32_t code){
    const auto key=std::make_pair(size,code);auto it=cache_.find(key);if(it!=cache_.end())return it->second;
    Glyph g;
    if(!FT_Set_Pixel_Sizes(face_,0,size)&&!FT_Load_Char(face_,code,FT_LOAD_RENDER)){
      const auto slot=face_->glyph;const auto& b=slot->bitmap;
      g.w=int(b.width);g.h=int(b.rows);g.left=slot->bitmap_left;g.top=slot->bitmap_top;g.advance=int(slot->advance.x>>6);
      g.alpha.assign(size_t(g.w)*g.h,0);
      for(int y=0;y<g.h;++y){
        const unsigned char* row=b.buffer+(b.pitch>=0?y:g.h-1-y)*std::abs(b.pitch);
        for(int x=0;x<g.w;++x)g.alpha[size_t(y)*g.w+x]=b.pixel_mode==FT_PIXEL_MODE_GRAY?row[x]:b.pixel_mode==FT_PIXEL_MODE_MONO?((row[x/8]&(0x80>>(x%8)))?255:0):0;
      }
    }
    return cache_.emplace(key,std::move(g)).first->second;
  }
public:
  ChineseText(){
    if(FT_Init_FreeType(&lib_))throw std::runtime_error("FreeType initialization failed");
    std::vector<std::pair<std::string,long>> candidates;
    const char* env=std::getenv("B54_FONT");
    if(env&&*env){const char* idx=std::getenv("B54_FONT_INDEX");candidates.emplace_back(env,idx?std::strtol(idx,nullptr,10):0);}
    candidates.insert(candidates.end(),{
      {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",2},
      {"/usr/share/fonts/opentype/noto/NotoSansCJKsc-Regular.otf",0},
      {"/usr/share/fonts/truetype/noto/NotoSansSC-Regular.ttf",0},
      {"/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",0},
      {"/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",0},
      {"/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",0},
      {"/usr/share/fonts/truetype/arphic-gbsn00lp/gbsn00lp.ttf",0}});
    for(const auto& f:candidates){
      if(FT_New_Face(lib_,f.first.c_str(),f.second,&face_))continue;
      if(!FT_Select_Charmap(face_,FT_ENCODING_UNICODE)&&FT_Get_Char_Index(face_,0x6df1)&&FT_Get_Char_Index(face_,0x5ea6)&&FT_Get_Char_Index(face_,0x5854))return;
      FT_Done_Face(face_);face_=nullptr;
    }
    FT_Done_FreeType(lib_);lib_=nullptr;throw std::runtime_error("B54 Chinese font missing: install fonts-noto-cjk or set B54_FONT/B54_FONT_INDEX");
  }
  ChineseText(const ChineseText&)=delete;ChineseText& operator=(const ChineseText&)=delete;
  ~ChineseText(){if(face_)FT_Done_Face(face_);if(lib_)FT_Done_FreeType(lib_);}
  cv::Size extent(const std::string& text,int size){
    int width=0;for(size_t i=0;i<text.size();)width+=std::max(1,glyph(size,next(text,i)).advance);
    return {width,size};
  }
  void put(cv::Mat& img,const std::string& text,cv::Point at,int size,cv::Scalar c){
    if(img.type()!=CV_8UC3)return;int pen=at.x;
    for(size_t i=0;i<text.size();){
      const auto& g=glyph(size,next(text,i));if(pen>=img.cols)break;
      const int left=pen+g.left,top=at.y-g.top;
      for(int y=std::max(0,-top);y<g.h&&y+top<img.rows;++y){
        auto* row=img.ptr<cv::Vec3b>(y+top);
        for(int x=std::max(0,-left);x<g.w&&x+left<img.cols;++x){
          const unsigned a=g.alpha[size_t(y)*g.w+x];if(!a)continue;auto& pixel=row[x+left];
          for(int k=0;k<3;++k)pixel[k]=static_cast<unsigned char>((unsigned(pixel[k])*(255-a)+unsigned(std::clamp(c[k],0.,255.))*a+127)/255);
        }
      }
      pen+=std::max(1,g.advance);
    }
  }
};
}
