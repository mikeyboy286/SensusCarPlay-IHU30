/* SPDX-License-Identifier: GPL-3.0-or-later
 * Actual secondary CarPlay-picture consumer for the IHU 3.0 GraphicsLib
 * surface path in aaayd/SensusAndroidAutoPlus, pinned at
 * 93e9860196d650f248c2351cb865b2ebbd9f1fd3 (src/clusterdec.c, src/clusterout.c).
 * Development source; NOT a vehicle-ready target. The caller must qualify
 * the exact hardware and explicitly supply the verified-output permit.
 * Do not substitute the 3.2 plane / shared navigation buffer implementation.
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

// C ABI as declared in the pinned project's unit.h and cluster.h. The
// cluster_picture is valid only until the next decoder call.
extern "C" {
struct Ihu30ClusterPicture {
    const uint8_t *y, *u, *v;
    int y_row, uv_row, w, h;
};
int clusterdec_open();
int clusterdec_push(const uint8_t*, uint32_t, Ihu30ClusterPicture*);
void clusterdec_close();
int clusterout_open();
int clusterout_draw(const Ihu30ClusterPicture*, int, int, int, int);
void clusterout_close();
int clusterout_held();
}

namespace ihu30map {
// Existing receiver.cpp already provides mapOver/mapPaused/mapPeek/mapPop/
// mapWant. Bind those five functions without changing the CarPlay protocol.
// connected must indicate an active SECOND screen with a recent message,
// not merely that the phone or the centre display is connected. permit must
// remain false until output ownership, vehicle warning priority, camera
// priority and restoration are verified on the exact hardware. Never link
// both this and dim::run for a single session.
struct LiveMapSource {
    bool (*over)();
    bool (*paused)();
    const uint8_t* (*peek)(unsigned&, unsigned&, unsigned&, bool);
    void (*pop)();
    void (*want)();
    bool (*connected)();
    bool (*permit)();
    void (*sleepMs)(unsigned);
    uint32_t (*nowMs)();
};
struct LiveMapStatus {
    unsigned decoded=0, drawn=0, dropped=0, error=0;
};
class LiveMapWorker {
    bool decoder_=false, surface_=false;
    bool needKey_=true, blocked_=false;
    uint32_t requested_=0;
    bool requestedOnce_=false;
    static constexpr unsigned W=640, H=480, Max=1024u*1024u;
    static bool valid(const Ihu30ClusterPicture &p) {
        return p.y && p.u && p.v && p.w==W && p.h==H &&
               p.y_row>=int(W) && p.y_row<=8192 &&
               p.uv_row>=int(W/2) && p.uv_row<=4096;
    }
    void release() {
        // On this worker's one thread, return the native surface BEFORE
        // destroying the decoder. Never keep displaying after disconnection.
        if(surface_) { clusterout_close(); surface_=false; }
        if(decoder_) { clusterdec_close(); decoder_=false; }
        needKey_=true;
    }
    void key(const LiveMapSource &s) {
        const uint32_t t=s.nowMs();
        if(!requestedOnce_ || uint32_t(t-requested_)>=1000u) {
            s.want(); requested_=t; requestedOnce_=true;
        }
        needKey_=true;
    }
public:
    LiveMapStatus status{};
    LiveMapWorker()=default;
    LiveMapWorker(const LiveMapWorker&)=delete;
    LiveMapWorker& operator=(const LiveMapWorker&)=delete;
    ~LiveMapWorker() { release(); }
    // One instance, one worker thread; all input and output on that thread.
    unsigned run(const LiveMapSource &s) {
        if(!s.over || !s.paused || !s.peek || !s.pop || !s.want ||
           !s.connected || !s.permit || !s.sleepMs || !s.nowMs)
            return status.error=1;
        while(!s.over()) {
            if(!s.permit() || !s.connected() || s.paused()) {
                release(); s.sleepMs(20); continue;
            }
            // Refuse to re-open after a native surface failure or a marker
            // from an interrupted run. No automatic dare() and no fallback.
            if(blocked_ || clusterout_held()) { status.error=2; break; }
            if(!decoder_) {
                if(!clusterdec_open()) { clusterdec_close(); status.error=3; break; }
                decoder_=true;
                key(s);
            }
            unsigned n=0,w=0,h=0;
            const uint8_t *packet=s.peek(n,w,h,needKey_);
            if(!packet) { s.sleepMs(4); continue; }
            // The negotiated map comes from the real session::flow queue.
            // The centre decoder and output never enter this worker.
            if(!n || n>Max || ((w||h) && (w!=W || h!=H))) {
                s.pop(); ++status.dropped; release(); key(s); continue;
            }
            Ihu30ClusterPicture picture{};
            const int r=clusterdec_push(packet,n,&picture);
            s.pop();
            if(r<0) { ++status.dropped; release(); key(s); continue; }
            if(r==0) continue;
            if(r!=1 || !valid(picture)) {
                ++status.dropped; release(); key(s); continue;
            }
            ++status.decoded; needKey_=false;
            // Recheck the permit after decode, before any display operation.
            if(s.over() || !s.connected() || !s.permit() || s.paused()) {
                release(); continue;
            }
            if(!surface_) {
                if(!clusterout_open()) { status.error=4; blocked_=true; break; }
                surface_=true;
            }
            // Use the phone's complete picture (including its own route UI).
            // No synthesized map, strip overlay, or raw display-register writes.
            if(!clusterout_draw(&picture,0,0,W,H)) {
                status.error=5; blocked_=true; break;
            }
            ++status.drawn;
        }
        release();
        return status.error;
    }
};
} // namespace ihu30map
