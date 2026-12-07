#include "test_support.hpp"
namespace fs = std::filesystem;
using namespace htmr::emr::vis_test;
int main(int argc,char** argv) try {
 check(argc>=2&&argc<=3,"usage: test_video_decode VIDEO_BINARY [FFMPEG]");
 Temp tmp;auto root=tmp.path;auto encoder=argc==3?argv[2]:ffmpeg();setenv("IMAGEIO_FFMPEG_EXE",encoder.c_str(),1);
 success({fs::absolute(argv[1]).string(),root.string()});
 auto p=root/"odd ; literal.mp4";auto info=probe(p);
 check(info["width"]==18&&info["height"]==16,"MP4 dimensions");
 check(info["codec_name"]=="h264"&&info["pix_fmt"]=="yuv420p","MP4 codec/pixel format");
 check(info["nb_read_frames"]=="3"&&info["avg_frame_rate"]=="25/2","MP4 count/fps");
 check(bytes(p).find("crf=10.0")!=std::string::npos,"quality8 CRF10 SEI");
 auto raw=decode(p).data;size_t stride=18*16*3;check(raw.size()==3*stride,"decoded size");
 for(size_t k=0;k<3;++k)for(size_t i=0;i<stride;i+=3)for(size_t c=0;c<3;++c){auto v=static_cast<unsigned char>(raw[k*stride+i+c]);check(c==k?v>=240:v<=15,"RGB/frame order/edge padding");}
 auto joined=probe(root/"joined.mp4");check(joined["nb_read_frames"]=="6"&&joined["width"]==18&&joined["height"]==16,"concat count/shape");check(decode(root/"joined.mp4").data==raw+raw,"concat decoded frames");check(fs::is_regular_file(root/"joined.txt"),"concat list");check(probe(root/"destructor.mp4")["nb_read_frames"]=="1","destructor flush");
 auto png=decode(root/"odd.png",true);check(png.shape==std::vector<size_t>({15,17,3}),"PNG shape");std::string red,pattern,gif;
 for(int y=0;y<15;++y)for(int x=0;x<17;++x){red+=std::string("\xff\0\0",3);pattern.push_back(char(x*13));pattern.push_back(char(y*17));pattern.push_back(char(x+y));}
 check(png.data==red,"PNG RGB");check(decode(root/"pattern.png",true).data==pattern,"PNG pattern");
 for(int k=0;k<3;++k)for(int i=0;i<17*15;++i)for(int c=0;c<3;++c)gif.push_back(c==k?char(255):0);
 auto g=decode(root/"odd.gif");check(g.shape==std::vector<size_t>({3,15,17,3})&&g.data==gif,"GIF shape/frame RGB");auto data=bytes(root/"odd.gif");check(data.find(std::string("NETSCAPE2.0\x03\x01\x02\x00\x00",16))!=std::string::npos,"GIF repeats");
 size_t pos=0,n=0;while((pos=data.find(std::string("\x21\xf9\x04",3),pos))!=std::string::npos){check(pos+6<data.size(),"GIF extension truncated");check(static_cast<unsigned char>(data[pos+4])+256*static_cast<unsigned char>(data[pos+5])==8,"GIF delay");++n;pos+=3;}check(n==3,"GIF control count");
 std::cout<<"MP4/PNG/GIF decode, edges, frame count, RGB, FPS and loop passed\n";return 0;
} catch(const std::exception& e){return failure(e);}
