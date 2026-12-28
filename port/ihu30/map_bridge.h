/* SPDX-License-Identifier: GPL-3.0-or-later
 * IHU 3.0 CarPlay map transport bridge, experimental source only.
 * Intended input: session::flow, the second H.264 stream of SensusCarPlay.
 * Intended backend: SensusAndroidAutoPlus native FFmpeg clusterdec API.
 * Output is an OWNED RAM buffer, not graphics registers or the physical DIM.
 * No backend is selected by default; this file is not a vehicle build target.
 */
#pragma once
#include <stddef.h>
#include <stdint.h>
#if defined(_WIN32) && (defined(__arm__) || defined(__thumb__) || defined(_M_ARM))
extern "C" void *memcpy(void *,const void *,size_t);
extern "C" void *memset(void *,int,size_t);
#else
#include <string.h>
#endif

namespace ihu30map {
constexpr unsigned Width=640, Height=480, Bytes=Width*Height*3/2;
constexpr unsigned MaxPacket=1024u*1024u;
// The software H.264 decoder returns planar YUV420 with borrowed pointers.
// A backend wrapper must validate its decoder ABI and frame storage first.
struct Planar420 { const uint8_t *y,*u,*v; unsigned yStride,uvStride,w,h; };
struct Decoder {
    bool (*open)(void*);
    // Annex B, returns 1 for a picture, 0 for config/no picture, -1 for loss.
    int (*push)(void*,const uint8_t*,unsigned,Planar420*);
    void (*close)(void*);
    void *context;
};
enum class Result { Idle, Frame, NeedKeyframe, Unsupported, Closed };
class MapBridge {
    Decoder backend_{};
    bool open_=false, ready_=false, key_=true;
    alignas(8) uint8_t pixels_[Bytes]{};
    static bool annexB(const uint8_t *p,unsigned n) {
        return p && n>=4 && p[0]==0 && p[1]==0 && (p[2]==1 || (n>=5 && p[2]==0 && p[3]==1));
    }
    bool copy(const Planar420 &f) {
        if(!f.y || !f.u || !f.v || f.w!=Width || f.h!=Height ||
           f.yStride<Width || f.uvStride<Width/2 || f.yStride>8192 || f.uvStride>4096) return false;
        for(unsigned r=0;r<Height;++r) memcpy(pixels_+r*Width,f.y+r*f.yStride,Width);
        uint8_t *dst=pixels_+Width*Height;
        for(unsigned r=0;r<Height/2;++r) {
            for(unsigned c=0;c<Width/2;++c) {
                dst[r*Width+2*c]=f.u[r*f.uvStride+c];
                dst[r*Width+2*c+1]=f.v[r*f.uvStride+c];
            }
        }
        return true;
    }
public:
    MapBridge()=default;
    MapBridge(const MapBridge&)=delete;
    MapBridge& operator=(const MapBridge&)=delete;
    ~MapBridge(){ stop(); }
    bool start(const Decoder &backend) {
        stop();
        if(!backend.open || !backend.push || !backend.close) return false;
        backend_=backend;
        open_=backend_.open(backend_.context);
        return open_;
    }
    void stop() {
        ready_=false; key_=true;
        if(open_) backend_.close(backend_.context);
        open_=false; backend_=Decoder{};
    }
    const uint8_t* frame() const { return ready_ ? pixels_ : nullptr; }
    Result push(const uint8_t *p,unsigned n) {
        ready_=false;
        if(!open_) return Result::Closed;
        if(n>MaxPacket || !annexB(p,n)) { key_=true; return Result::NeedKeyframe; }
        Planar420 f{};
        const int ret=backend_.push(backend_.context,p,n,&f);
        if(ret==0) return Result::Idle;
        if(ret!=1) { key_=true; return Result::NeedKeyframe; }
        if(!copy(f)) { key_=true; return Result::Unsupported; }
        ready_=true; key_=false;
        return Result::Frame;
    }
    // Matches hw::Source in the upstream decoder (mapPeek/mapPop/mapWant).
    // The calling receiver owns the queue and calls this on its map thread only.
    // No variable stream ID or Android Auto channel number is assumed here.
    template<class Source> Result service(Source &src) {
        if(!open_) return Result::Closed;
        if(src.over()) { stop(); return Result::Closed; }
        if(src.paused()) { ready_=false; return Result::Idle; }
        unsigned n=0,w=0,h=0;
        const uint8_t *p=src.peek(n,w,h,key_);
        if(!p) { ready_=false; return Result::Idle; }
        Result r=Result::Unsupported;
        if((!w&&!h)||(w==Width&&h==Height)) r=push(p,n);
        else { ready_=false; key_=true; }
        src.pop();
        if(r==Result::Unsupported || r==Result::NeedKeyframe) src.want();
        return r;
    }
};
} // namespace ihu30map

#ifdef IHU30_MAP_BRIDGE_SELFTEST
// Host-only contract test, no phone, no graphics API and no vehicle connection.
#include <assert.h>
#include <stdio.h>
namespace {
using namespace ihu30map;
static uint8_t y[648*480],u[324*240],v[324*240];
struct Mock { bool opened=false; int result=1; unsigned width=640; };
static bool openMock(void *x) { static_cast<Mock*>(x)->opened=true; return true; }
static int pushMock(void *x,const uint8_t*,unsigned,Planar420 *f) {
    Mock &s=*static_cast<Mock*>(x);
    assert(s.opened); *f={y,u,v,648,324,s.width,480}; return s.result;
}
static void closeMock(void *x) { static_cast<Mock*>(x)->opened=false; }
static const uint8_t fixture[]={0,0,0,1,0x65,0x80};
struct Queue {
    bool ended=false,wait=false,available=true; unsigned width=640,popped=0,wanted=0;
    bool over(){return ended;} bool paused(){return wait;}
    const uint8_t* peek(unsigned &n,unsigned &w,unsigned &h,bool){n=sizeof fixture;w=width;h=480;return available?fixture:nullptr;}
    void pop(){++popped;available=false;} void want(){++wanted;}
};
}
int main(){
    using namespace ihu30map;
    static MapBridge b; Mock m; Queue q;
    memset(y,19,sizeof y); memset(u,73,sizeof u); memset(v,152,sizeof v);
    assert(b.service(q)==Result::Closed && !b.frame());
    assert(b.start({openMock,pushMock,closeMock,&m}) && m.opened);
    assert(b.service(q)==Result::Frame && b.frame() && q.popped==1);
    assert(b.frame()[0]==19 && b.frame()[Width*Height-1]==19);
    assert(b.frame()[Width*Height]==73 && b.frame()[Width*Height+1]==152 && b.frame()[Bytes-1]==152);
    assert(b.service(q)==Result::Idle && !b.frame());
    q.available=true; q.width=768; assert(b.service(q)==Result::Unsupported && !b.frame() && q.wanted==1);
    q.available=true; q.width=640; m.result=-1; assert(b.service(q)==Result::NeedKeyframe && !b.frame() && q.wanted==2);
    m.result=1; m.width=0; q.available=true; assert(b.service(q)==Result::Unsupported && !b.frame());
    m.width=640; q.available=true; assert(b.service(q)==Result::Frame && b.frame());
    q.wait=true; assert(b.service(q)==Result::Idle && !b.frame());
    q.ended=true; assert(b.service(q)==Result::Closed && !m.opened && !b.frame());
    puts("PASS: separate CarPlay map bridge, YUV420 to NV12 and fail-closed queue contract");
}
#endif
