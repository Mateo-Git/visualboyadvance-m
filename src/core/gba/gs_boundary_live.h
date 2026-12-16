#pragma once
#include "gs_boundary_pcm.h"
namespace gs_boundary_live {
using namespace gs_boundary;
inline void reset(){if(gs_boundary_pcm::active()){std::lock_guard<std::mutex> guard(mutex());gs_boundary_pcm::reset();}}
inline void capture(U32 addr,U32 dst,U32 rem,U32 a,U32 b,U32 r3,U32 r8,U32 lr,const unsigned char* iw,const unsigned char* rom,const unsigned char* ew=nullptr){
    if(!gs_boundary_pcm::active()||!iw||addr!=0x03006fc0u||rem!=176u||r3!=3168u||r8!=0xff00ff00u||lr!=0x80008000u||destination(dst)<0)return;
    const auto p=iw+0x6fc0;if(read32(p)!=a||read32(p+4)!=b||!signature(rom))return;
    std::lock_guard<std::mutex> guard(mutex());
    gs_boundary_pcm::capture(decode(p),destination(dst),ew);
}
} // namespace gs_boundary_live
