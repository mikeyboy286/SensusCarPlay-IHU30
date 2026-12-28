/* SPDX-License-Identifier: GPL-3.0-or-later
 * IHU 3.0 map bridge binding to the native GPLv3 decoder in Android Auto+.
 * Build only with a separately verified link of that project's clusterdec.c,
 * ihu/h264 and compatible WinCE ARM SDK. The AA+ physical output modules are
 * deliberately not included or called here. Only decoded RAM is returned.
 */
#include "map_bridge.h"
extern "C" {
#include "cluster.h" // aaayd/SensusAndroidAutoPlus src/cluster.h
}

namespace ihu30map {
namespace {
// Android Auto+'s clusterdec API is a process-wide, one-worker decoder.
static unsigned claimed;
static bool openNative(void*) {
    if(__atomic_exchange_n(&claimed,1u,__ATOMIC_ACQ_REL)) return false;
    if(clusterdec_open()==1) return true;
    clusterdec_close();
    __atomic_store_n(&claimed,0u,__ATOMIC_RELEASE);
    return false;
}
static int pushNative(void*, const uint8_t *p, unsigned n, Planar420 *out) {
    if(!out || !p || !n || n>MaxPacket || !__atomic_load_n(&claimed,__ATOMIC_ACQUIRE)) return -1;
    cluster_picture f{};
    const int got=clusterdec_push(p,n,&f);
    if(got!=1) return got==0?0:-1;
    if(!f.y || !f.u || !f.v || f.w!=int(Width) || f.h!=int(Height) ||
       f.y_row<int(Width) || f.uv_row<int(Width/2) || f.y_row>8192 || f.uv_row>4096) return -1;
    *out={f.y,f.u,f.v,unsigned(f.y_row),unsigned(f.uv_row),unsigned(f.w),unsigned(f.h)};
    return 1;
}
static void closeNative(void*) {
    if(!__atomic_load_n(&claimed,__ATOMIC_ACQUIRE)) return;
    clusterdec_close();
    __atomic_store_n(&claimed,0u,__ATOMIC_RELEASE);
}
}
// Start from the CarPlay receiver's map thread, not its main-screen decoder.
Decoder clusterBackend(){ return {openNative,pushNative,closeNative,nullptr}; }
}
