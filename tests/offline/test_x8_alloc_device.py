"""Host replay of the R580 reply. Supply NV580_ROOT pointing at 580.178.04.
Run directly with --mutate to check the negative controls too.
"""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(os.environ.get("X8_ROOT", Path(__file__).resolve().parents[2]))
SRC = ROOT / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"

PRE = r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include <errno.h>
#include "nvkms-api.h"
#include "class/clca7e.h"
typedef uint32_t u32;
typedef uint64_t u64;
typedef unsigned char u8;
#define U64_MAX UINT64_MAX
#define NV_RS_KMS_ABI_FLAG_GMC 1
struct nv_rs_kms_device { struct {u32 boot0, rm_abi_flags;} caps; };
static int enabled, samples;
static _Bool nv_rs_stock_surface_replies(void) { samples++;return enabled; }
typedef struct NvKmsAllocDeviceReply Reply;
#define FIELD(name,at) _Static_assert(offsetof(Reply,name)==(at),#name)
_Static_assert(sizeof(Reply)==888,"R580 reply");
_Static_assert(offsetof(struct NvKmsAllocDeviceParams,reply)==624,"prefix");
_Static_assert(sizeof(struct NvKmsAllocDeviceParams)==1512,"params");
_Static_assert(offsetof(Reply,requiresVrrSemaphores)==52,"preserved prefix");
FIELD(surfaceAlignment,60);
FIELD(maxWidthInBytes,64);
FIELD(maxWidthInPixels,68);
FIELD(maxHeightInPixels,72);
FIELD(maxCursorSize,76);
FIELD(supportsVblankSemControl,866);
#define BITS(x) (((1 ? x) - (0 ? x)) + 1U)
#define MAXVAL(x) ((1U << BITS(x))-1U)
_Static_assert(MAXVAL(NVCA7E_SET_PLANAR_STORAGE_PITCH)==8191,"CA7E pitch");
_Static_assert(MAXVAL(NVCA7E_SET_SIZE_IN_WIDTH)==65535,"CA7E width");

struct params {u64 address;u32 size;};
static int fill(const struct nv_rs_kms_device *kms_dev, const struct params *p,
                u8 *zeros, const u8 head_bytes[52]) {
    u8 head[52];
    u32 alignment=0;
    size_t reply_len;
    memcpy(head,head_bytes,sizeof(head));
"""

POST = r"""
    return 0;
}
static unsigned char raw[65536+48], expected[sizeof(raw)], seed[52];
int main(void){
    static const unsigned chips[]={0x1b2000a1,0x1b3000a1,0x1b5000a1,0x176000a1,
        0x1b2001a1,0x1b3001a1,0x1b4000a1,0,~0U,0x1b2f00aa,0x1b3f00aa};
    unsigned int count=0,hits=0;
    const unsigned int prefix=offsetof(struct NvKmsAllocDeviceParams,reply);
    for(unsigned k=0;k<52;k++)seed[k]=(u8)(k*19+3);
    memset(raw,0x65,sizeof(raw));
    for(unsigned i=0;i<sizeof(chips)/sizeof(*chips);i++){
        for(unsigned alt=0;alt<2;alt++)for(int on=1;on>=0;on--){
            struct nv_rs_kms_device dev={{chips[i],alt}};
            /* Include the unknown chip and a NULL device below. */
            enabled=on;
            for(unsigned trial=0;trial<=65540U;trial++){
                unsigned size = trial<3 ? (unsigned[]){1512,1511,1513}[trial] : trial-3;
                if(trial>=3 && size>=1511 && size<=1513)continue;
                struct params p={1,size};
                int permitted=(size>=prefix+52 && size<=65536);
                int full=permitted && size==sizeof(struct NvKmsAllocDeviceParams);
                int active=full && on && !alt && (i<2 || i>=9);
                unsigned n=permitted?size-prefix:0;
                Reply oracle;
                unsigned char *buf=raw+13;
                /* The driver supplies a fresh kzalloc. No tail write can
                 * survive the full comparison including both red zones. */
                memset(raw,0xa7,n+29);
                if(permitted)memset(buf,0,n);
                memcpy(expected,raw,n+29);
                if(permitted)memcpy(expected+13,seed,52);
                if(active){
                    memset(&oracle,0,sizeof(oracle));
                    memcpy(&oracle,seed,52);
                    oracle.surfaceAlignment=4096;
                    oracle.maxWidthInBytes=MAXVAL(NVCA7E_SET_PLANAR_STORAGE_PITCH)*64U;
                    oracle.maxWidthInPixels=32767;
                    oracle.maxHeightInPixels=32767;
                    memcpy(expected+13,&oracle,sizeof(oracle));
                    hits++;
                }
                samples=0;
                int rc=fill(&dev,&p,buf,seed);
                if(rc!=(permitted?0:-EINVAL) || samples>1 || memcmp(raw,expected,n+29)){
                    unsigned j=0;
                    while(j<n+29 && raw[j]==expected[j])j++;
                    fprintf(stderr,"mismatch size=%u on=%u chip=%x alt=%u byte=%d rc=%d\n",
                            size,on,chips[i],alt,(int)j-13,rc);
                    return 1;
                }
                count++;
            }
        }
    }
    struct params p={1,1512};
    memset(raw,0,sizeof(raw));
    if(fill(NULL,&p,raw,seed)||memcmp(raw,seed,52))return 2;
    for(unsigned j=52;j<888;j++)if(raw[j])return 3;
    p.address=0;
    if(fill(NULL,&p,raw,seed)!=-EINVAL)return 4;
    p.address=UINT64_MAX-1511;
    if(fill(NULL,&p,raw,seed)!=-EINVAL)return 5;
    if(hits!=4)return 6;
    printf("PASS %u full-buffer comparisons, sizeof=888 at 624, %u positive gates, null and wrap checks\n",count,hits);
    return 0;
}
"""


def extract(text):
    fn = text.split("static long nv_rs_modeset_alloc_device(",1)[1]
    helper = re.search(r"^static u32 nv_rs_surface_alignment\(.*?^\}",text,re.M|re.S)[0]
    offset = re.search(r"^#define NV_RS_KMS_ALLOC_DEVICE_REPLY_OFFSET\s+\d+u",text,re.M)[0]
    guard=fn[fn.index("if (!p->address"):fn.index("if (copy_from_user")]
    snapshot=re.search(r"^\s*alignment = nv_rs_surface_alignment\(kms_dev\);",fn,re.M)[0]
    length=re.search(r"^\s*reply_len = p->size - NV_RS_KMS_ALLOC_DEVICE_REPLY_OFFSET;",fn,re.M)[0]
    writes=fn[fn.index("memcpy(zeros, &head,"):fn.index("if (copy_to_user")]
    return helper, offset+"\n"+guard.rstrip()+"\n"+snapshot.lstrip()+length+"\n"+writes


def run(text, sdk, tmp):
    helper,body=extract(text)
    unit=PRE.replace("struct params {",helper+"\nstruct params {")+body+POST
    exe = Path(tmp)/("reply.exe" if os.name=="nt" else "reply")
    cc = [os.environ.get("CC","gcc"),"-std=gnu11","-m64","-O2","-Wall","-Werror"]
    if os.name=="nt":
        cc.extend(["-D__linux__=1","-fno-ms-extensions","-mno-ms-bitfields"])
    cc.extend("-I"+str(sdk/p) for p in INCLUDES)
    subprocess.run(cc+["-x","c","-","-o",str(exe)],input=unit,text=True,check=True,timeout=40)
    return subprocess.run([exe],text=True,capture_output=True,timeout=80)


INCLUDES=['src/common/unix/common/inc','src/nvidia-modeset/interface','src/common/sdk/nvidia/inc','src/common/inc','src/nvidia/inc','src/nvidia/inc/libraries','src/nvidia-modeset/include','src/nvidia-modeset/src','kernel-open/nvidia-modeset']
def check(sdk,mutate=False):
    m=SRC.read_text(encoding="utf-8")
    assert (sdk/"src/nvidia-modeset/interface/nvkms-api.h").is_file(), "R580 tree required"
    with tempfile.TemporaryDirectory() as tmp:
        result=run(m,sdk,tmp)
        assert result.returncode==0,result.stderr
        print(result.stdout.strip())
        if mutate:
            for old,new in [
                ("0x1fffU << 6","0x1fffU << 5"),
                ("dimension = 0x7fffU","dimension = 0xffffU"),
                ("zeros + 68,", "zeros + 69,"),
                ("zeros + 72,", "zeros + 866,"),
                ("reply_len == 888U","reply_len >= 888U"),
                ("!nv_rs_stock_surface_replies()", "nv_rs_stock_surface_replies()"),
                ("0x1b300000U) ? 0x1000U","0x1b400000U) ? 0x1000U"),
            ]:
                start=m.index("static u32 nv_rs_surface_alignment(")
                assert old in m[start:]
                planted=m[:start]+m[start:].replace(old,new,1)
                result=run(planted,sdk,tmp)
                assert result.returncode==1 and "mismatch" in result.stderr,old
                print("caught",new,result.stderr.strip())


@unittest.skipUnless(os.environ.get("NV580_ROOT"), "point NV580_ROOT at extracted 580.178.04 sources")
class Caps(unittest.TestCase):
    def test_device_reply(self):
        check(Path(os.environ["NV580_ROOT"]).resolve())


if __name__=="__main__":
    if len(sys.argv)>1 and sys.argv[1]=="--headers":
        check(Path(sys.argv[2]).resolve(),"--mutate" in sys.argv[3:])
    else:
        unittest.main()
