#include <mkl_service.h>
#include <mkl_vml.h>
#include <dlfcn.h>
#include <cstring>
extern "C" {
__attribute__((visibility("default"))) const char* htmr_bridge_version(){
 static char version[256]; MKL_Get_Version_String(version,256);return version;
}
__attribute__((visibility("default"))) const char* htmr_bridge_provider(int op){
 Dl_info info{};void* p=op==0?reinterpret_cast<void*>(&vmdSin):op==1?reinterpret_cast<void*>(&vmdCos):reinterpret_cast<void*>(&MKL_Get_Version_String);
 return dladdr(p,&info)?info.dli_fname:nullptr;
}
__attribute__((visibility("default"))) double htmr_bridge_trig(double x,int op){
 double y;constexpr auto mode=VML_HA|VML_FTZDAZ_OFF|VML_ERRMODE_IGNORE;
 if(op==0)vmdSin(1,&x,&y,mode);else vmdCos(1,&x,&y,mode);return y;
}
}
