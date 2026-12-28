#!/usr/bin/env python3
"""Build-only Cortex-A9 proof: CarPlay projection::Flow -> MapBridge -> actual
Android Auto+ clusterdec / FFmpeg -> owned NV12. NO phone session, DIM device,
service, manifest or installable package. Do not run this as a vehicle app.
GPL-3.0-or-later. Both source trees are checked out by the read-only CI job.
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import hashlib, importlib.util, re, subprocess, sys

ROOT=Path(__file__).resolve().parents[2]
PORT=ROOT/'port'/'ihu30'
AA=Path(sys.argv[1]).resolve()
OUT=ROOT/'build'/'ihu30-map-linkproof'
PIN='93e9860196d650f248c2351cb865b2ebbd9f1fd3'

HARNESS=r'''
#include <ihu/ihu.h>
#include "map_bridge.h"
#include "copy.h"
#include "flow.h"
#include "h264.h"
#include "fixture.h"
namespace ihu30map { Decoder clusterBackend(); }
extern "C" void log_line(int, const char*, ...) {} // no disk, network or vehicle telemetry
// Avoid C++ exit handlers: the only nontrivial object is explicitly destroyed.
inline void *operator new(size_t,void *space){ return space; }
static alignas(8) unsigned char bridgeStorage[sizeof(ihu30map::MapBridge)];
static projection::Flow<1024*1024> flow;
static unsigned keyRequests;
struct Queue {
    bool over(){return false;}
    bool paused(){return false;}
    const uint8_t* peek(unsigned &n,unsigned &w,unsigned &h,bool){
        const uint8_t *p=flow.peek(n);
        if(p&&(projection::inspect(p,n).mask&projection::NalSps)){
            const auto s=projection::pictureSize(p,n);
            w=(unsigned)s.w;h=(unsigned)s.h;
        }
        return p;
    }
    void pop(){flow.pop();}
    void want(){++keyRequests;}
};
extern "C" int ihu_main(void){
    using namespace ihu30map;
    MapBridge *bridge=new(bridgeStorage) MapBridge;
    if(!bridge->start(clusterBackend())) { bridge->~MapBridge(); return 1; }
    Queue src; unsigned frames=0; flow.clear();
    unsigned checksum=0; int rc=0;
    for(unsigned i=0;i<sizeof fixture/sizeof *fixture;i++){
        if(!flow.put(fixture[i].data,fixture[i].size)){ rc=2;break; }
        auto r=bridge->service(src);
        if(r!=Result::Frame || !bridge->frame()) {rc=3;break;}
        ++frames;
        const uint8_t *p=bridge->frame();
        for(unsigned j=0;j<Bytes;j+=131) checksum=checksum*33u+p[j];
    }
    if(!rc && (frames!=sizeof fixture/sizeof *fixture || !checksum || keyRequests)) rc=4;
    bridge->stop(); bridge->~MapBridge();
    return rc;
}
'''

def fixture():
    ffmpeg=__import__('imageio_ffmpeg').get_ffmpeg_exe()
    raw=OUT/'sample.h264'
    subprocess.check_call([ffmpeg,'-hide_banner','-loglevel','error','-y','-f','lavfi','-i','testsrc2=size=640x480:rate=15','-frames:v','3','-c:v','libx264','-preset','ultrafast','-tune','zerolatency','-profile:v','baseline','-pix_fmt','yuv420p','-x264-params','aud=1:keyint=30:min-keyint=30:scenecut=0','-f','h264',str(raw)])
    nals=[n for n in re.split(b'\x00\x00\x00?\x01',raw.read_bytes()) if n]
    groups=[]
    for n in nals:
        t=n[0]&31
        if t==9: groups.append([])
        elif not groups: raise RuntimeError('missing AUD')
        groups[-1].append(n)
    assert len(groups)==3 and all(g for g in groups)
    assert {7,8,5} <= {n[0]&31 for n in groups[0]}
    contents=[]; headers=[]
    for i,group in enumerate(groups):
        data=b''.join(b'\0\0\0\1'+n for n in group)
        size=len(data); assert 0<size<512*1024
        # projection::Flow copies words, so the input must be rounded and aligned.
        data+=b'\0'*((-size)%4)
        headers.append('alignas(8) static const unsigned char frame%d[]={%s};'%(i,','.join(map(str,data))))
        contents.append('{frame%d,%d}'%(i,size))
    headers.append('static const struct { const unsigned char *data; unsigned size; } fixture[]={%s};'%(','.join(contents)))
    (OUT/'fixture.h').write_text('\n'.join(headers)+'\n')


def main():
    actual=subprocess.check_output(['git','-C',str(AA),'rev-parse','HEAD'],text=True).strip()
    assert actual==PIN, (actual,PIN)
    OUT.mkdir(parents=True,exist_ok=True)
    fixture()
    (OUT/'linkproof.cpp').write_text(HARNESS.replace('static alignas(8)','alignas(8) static'))
    # Reuse the pinned project's real stack-page preparation, without linking
    # its Android Auto session, transport, graphics or device code.
    session=(AA/'src'/'session.c').read_text(encoding='utf-8')
    m=re.search(r'__attribute__\(\(noinline\)\) void touch_stack\(int pages\)\s*\{[^}]+\}',session)
    assert m, 'pinned touch_stack implementation not found'
    (OUT/'stack.c').write_text('/* SPDX-License-Identifier: GPL-3.0; from pinned AA+ src/session.c */\n'+m.group(0)+'\n')
    # Use the pinned decoder project's own documented build recipe and SDK.
    spec=importlib.util.spec_from_file_location('aa_build',AA/'build.py')
    aa=importlib.util.module_from_spec(spec);spec.loader.exec_module(aa)
    sdk=AA/'ihu'/'openihu'
    tc=aa.toolchain.Ihu(str(sdk),str(OUT))
    tc.imports('coredll',[str(sdk/'spec'/'coredll.spec'),str(AA/'ihu'/'coredll_auto.spec')])
    base=tc.cflags+['-I',str(AA/'ihu'/'libc'),'-I',str(AA/'core'),'-I',str(AA/'src')]
    ff=tc.cflags+aa.FF_FLAGS+['-mfpu=neon','-I',aa.FF_PORT,'-I',str(Path(aa.FF_PORT)/'libc'),'-I',aa.FF]
    cxx=base+tc.cxxflags+['-std=c++17','-mfpu=neon','-I',str(PORT),'-I',str(ROOT/'src'),'-I',str(OUT),'-Wall','-Wextra']
    jobs=[(tc.cc+ff,Path(s)) for s in aa.ffmpeg_sources(True)]
    jobs += [(tc.cc+base+['-Wall','-Wextra'],AA/'src'/'clusterdec.c'),(tc.cxx+cxx,PORT/'cluster_backend.cpp'),(tc.cxx+cxx,OUT/'linkproof.cpp'),(tc.cc+base,OUT/'stack.c')]
    def compile_one(item):
        i,(cmd,src)=item
        obj=OUT/('%03d-%s.o'%(i,src.stem))
        subprocess.check_call(cmd+['-c',str(src),'-o',str(obj)])
        return str(obj)
    with ThreadPoolExecutor(max_workers=4) as threads:
        objs=list(threads.map(compile_one,enumerate(jobs)))
    exe=Path(tc.link('Ihu30CarPlayMapLinkProof.exe',objs,['coredll']))
    data=exe.read_bytes();assert data[:2]==b'MZ'
    for s in ('ReadProcessMemory','WriteProcessMemory','VirtualAllocEx','DIPOQUEUEMEM','NVideoSurface','WinInet','ws2.dll','libomxr_core.dll'):
        assert s.encode() not in data and s.encode('utf-16le') not in data,s
    (OUT/'LINK.txt').write_text('Native Cortex-A9 CarPlay queue and parser + real AA+ software H.264 decoder + NV12 handoff linked. Not executed on target; no live iPhone, hardware output, manifest or installable package.\nAA+ commit '+PIN+'\nSHA256 '+hashlib.sha256(data).hexdigest()+'\n')
    print('PASS: real CarPlay queue and real software decoder cross-linked for Cortex-A9; execution not verified')

if __name__=='__main__': main()
