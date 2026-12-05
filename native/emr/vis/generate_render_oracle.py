#!/usr/bin/env python3
"""Generate reference CPU images and embedded Pillow glyphs; never used at runtime.

Usage: oracle-env/bin/python generate_render_oracle.py --reference REF --output DIR
       oracle-env/bin/python generate_render_oracle.py --embed-font render.cpp
Font data: Pillow's bundled Aileron Regular subset (CC0 1.0 Universal).
The embedded records preserve the oracle's FreeType rasterization, not a substitute
font. Exact integral sizes 8..32, 48, 64; all cmap characters plus .notdef.
Other positive sizes use a nearest-size bitmap scaling fallback in C++.
"""
import argparse
import base64
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import zlib

import numpy as np
import PIL
from PIL import Image, ImageFont, features


FONT_NOTICE = """Embedded font bitmap notice
Aileron Regular by Sora Sagano (dot colon), subset bundled with Pillow.
Original font name-table copyright notice: "No Rights Reserved."
License: CC0 1.0 Universal. This font is not licensed under the SIL OFL.
Font origin: https://dotcolon.net/fonts/aileron/
Pillow provenance: https://github.com/python-pillow/Pillow/pull/7354
License text: CC0-1.0 from /usr/share/common-licenses/CC0-1.0;
canonical https://creativecommons.org/publicdomain/zero/1.0/legalcode.txt

Rasterized from Pillow 13.0.0 / FreeType 2.14.3. Exact embedded sizes:
8 through 32 inclusive, 48, and 64. Default draw_text size 14 and
compose_panels size 16 are included. Other positive sizes up to 4096 use
nearest-size bitmap scaling, with no claim of original FreeType parity.

Regenerate from the repository root using the pinned oracle environment:
../htmr-oracle-env/bin/python native/emr/vis/generate_render_oracle.py \
  --embed-font native/emr/vis/render.cpp
Generate reference images (Python is never used by production rendering):
../htmr-oracle-env/bin/python native/emr/vis/generate_render_oracle.py \
  --reference ../htmr-reference-emr --output /tmp/htmr-vis-render
Run the native test with /tmp/htmr-vis-render/oracle.json as its only argument.

Creative Commons Legal Code

CC0 1.0 Universal

    CREATIVE COMMONS CORPORATION IS NOT A LAW FIRM AND DOES NOT PROVIDE
    LEGAL SERVICES. DISTRIBUTION OF THIS DOCUMENT DOES NOT CREATE AN
    ATTORNEY-CLIENT RELATIONSHIP. CREATIVE COMMONS PROVIDES THIS
    INFORMATION ON AN "AS-IS" BASIS. CREATIVE COMMONS MAKES NO WARRANTIES
    REGARDING THE USE OF THIS DOCUMENT OR THE INFORMATION OR WORKS
    PROVIDED HEREUNDER, AND DISCLAIMS LIABILITY FOR DAMAGES RESULTING FROM
    THE USE OF THIS DOCUMENT OR THE INFORMATION OR WORKS PROVIDED
    HEREUNDER.

Statement of Purpose

The laws of most jurisdictions throughout the world automatically confer
exclusive Copyright and Related Rights (defined below) upon the creator
and subsequent owner(s) (each and all, an "owner") of an original work of
authorship and/or a database (each, a "Work").

Certain owners wish to permanently relinquish those rights to a Work for
the purpose of contributing to a commons of creative, cultural and
scientific works ("Commons") that the public can reliably and without fear
of later claims of infringement build upon, modify, incorporate in other
works, reuse and redistribute as freely as possible in any form whatsoever
and for any purposes, including without limitation commercial purposes.
These owners may contribute to the Commons to promote the ideal of a free
culture and the further production of creative, cultural and scientific
works, or to gain reputation or greater distribution for their Work in
part through the use and efforts of others.

For these and/or other purposes and motivations, and without any
expectation of additional consideration or compensation, the person
associating CC0 with a Work (the "Affirmer"), to the extent that he or she
is an owner of Copyright and Related Rights in the Work, voluntarily
elects to apply CC0 to the Work and publicly distribute the Work under its
terms, with knowledge of his or her Copyright and Related Rights in the
Work and the meaning and intended legal effect of CC0 on those rights.

1. Copyright and Related Rights. A Work made available under CC0 may be
protected by copyright and related or neighboring rights ("Copyright and
Related Rights"). Copyright and Related Rights include, but are not
limited to, the following:

  i. the right to reproduce, adapt, distribute, perform, display,
     communicate, and translate a Work;
 ii. moral rights retained by the original author(s) and/or performer(s);
iii. publicity and privacy rights pertaining to a person's image or
     likeness depicted in a Work;
 iv. rights protecting against unfair competition in regards to a Work,
     subject to the limitations in paragraph 4(a), below;
  v. rights protecting the extraction, dissemination, use and reuse of data
     in a Work;
 vi. database rights (such as those arising under Directive 96/9/EC of the
     European Parliament and of the Council of 11 March 1996 on the legal
     protection of databases, and under any national implementation
     thereof, including any amended or successor version of such
     directive); and
vii. other similar, equivalent or corresponding rights throughout the
     world based on applicable law or treaty, and any national
     implementations thereof.

2. Waiver. To the greatest extent permitted by, but not in contravention
of, applicable law, Affirmer hereby overtly, fully, permanently,
irrevocably and unconditionally waives, abandons, and surrenders all of
Affirmer's Copyright and Related Rights and associated claims and causes
of action, whether now known or unknown (including existing as well as
future claims and causes of action), in the Work (i) in all territories
worldwide, (ii) for the maximum duration provided by applicable law or
treaty (including future time extensions), (iii) in any current or future
medium and for any number of copies, and (iv) for any purpose whatsoever,
including without limitation commercial, advertising or promotional
purposes (the "Waiver"). Affirmer makes the Waiver for the benefit of each
member of the public at large and to the detriment of Affirmer's heirs and
successors, fully intending that such Waiver shall not be subject to
revocation, rescission, cancellation, termination, or any other legal or
equitable action to disrupt the quiet enjoyment of the Work by the public
as contemplated by Affirmer's express Statement of Purpose.

3. Public License Fallback. Should any part of the Waiver for any reason
be judged legally invalid or ineffective under applicable law, then the
Waiver shall be preserved to the maximum extent permitted taking into
account Affirmer's express Statement of Purpose. In addition, to the
extent the Waiver is so judged Affirmer hereby grants to each affected
person a royalty-free, non transferable, non sublicensable, non exclusive,
irrevocable and unconditional license to exercise Affirmer's Copyright and
Related Rights in the Work (i) in all territories worldwide, (ii) for the
maximum duration provided by applicable law or treaty (including future
time extensions), (iii) in any current or future medium and for any number
of copies, and (iv) for any purpose whatsoever, including without
limitation commercial, advertising or promotional purposes (the
"License"). The License shall be deemed effective as of the date CC0 was
applied by Affirmer to the Work. Should any part of the License for any
reason be judged legally invalid or ineffective under applicable law, such
partial invalidity or ineffectiveness shall not invalidate the remainder
of the License, and in such case Affirmer hereby affirms that he or she
will not (i) exercise any of his or her remaining Copyright and Related
Rights in the Work or (ii) assert any associated claims and causes of
action with respect to the Work, in either case contrary to Affirmer's
express Statement of Purpose.

4. Limitations and Disclaimers.

 a. No trademark or patent rights held by Affirmer are waived, abandoned,
    surrendered, licensed or otherwise affected by this document.
 b. Affirmer offers the Work as-is and makes no representations or
    warranties of any kind concerning the Work, express, implied,
    statutory or otherwise, including without limitation warranties of
    title, merchantability, fitness for a particular purpose, non
    infringement, or the absence of latent or other defects, accuracy, or
    the present or absence of errors, whether or not discoverable, all to
    the greatest extent permissible under applicable law.
 c. Affirmer disclaims responsibility for clearing rights of other persons
    that may apply to the Work or any use thereof, including without
    limitation any person's Copyright and Related Rights in the Work.
    Further, Affirmer disclaims responsibility for obtaining any necessary
    consents, permissions or other rights required for any use of the
    Work.
 d. Affirmer understands and acknowledges that Creative Commons is not a
    party to this document and has no duty or obligation with respect to
    this CC0 or use of the Work.
"""


def cmap_chars(data):
    # Read the bundled font's Unicode BMP cmap, without a fonttools dependency.
    u16 = lambda at: struct.unpack_from('>H', data, at)[0]
    u32 = lambda at: struct.unpack_from('>I', data, at)[0]
    tables = {data[12+i*16:16+i*16]: u32(20+i*16) for i in range(u16(4))}
    base = tables[b'cmap']
    result = set()
    for i in range(u16(base+2)):
        rec = base+4+8*i
        if u16(rec) not in (0,3):
            continue
        sub = base+u32(rec+4)
        if u16(sub) != 4:
            continue
        count = u16(sub+6)//2
        for j in range(count):
            end = u16(sub+14+2*j)
            start = u16(sub+16+2*count+2*j)
            result.update(range(start,min(end,65534)+1))
    return sorted(result)


def embed_font(path):
    font = ImageFont.load_default(size=14)
    chars = cmap_chars(font.font_bytes)
    # U+10FFFF is the missing-glyph fallback.
    chars = sorted(set(chars+[0x10ffff]))
    sizes=list(range(8,33))+[48,64]
    raw = bytearray(struct.pack('<II',len(sizes),len(chars)))
    for size in sizes:
        raw.extend(struct.pack('<I',size))
        f = ImageFont.load_default(size=size)
        for code in chars:
            char = chr(code)
            mask, offset = f.getmask2(char, mode='L')
            advance = f.getlength(char)
            assert advance == int(advance), 'atlas expects BASIC integer advances'
            raw.extend(struct.pack('<IhhHHH',code,*offset,*mask.size,int(advance)))
            raw.extend(bytes(mask))
    compressed=zlib.compress(raw,9)
    provenance={'pillow':PIL.__version__,'freetype':features.version_module('freetype2'),
                'font_sha256':hashlib.sha256(font.font_bytes).hexdigest(),
                'glyph_data_sha256':hashlib.sha256(raw).hexdigest(),
                'sizes':sizes,'characters':len(chars),'license':'CC0-1.0, Aileron Regular by Sora Sagano'}
    lines=['// FONT_DATA_BEGIN: generated by generate_render_oracle.py --embed-font.',
           '/*\n'+FONT_NOTICE+'*/',
           '// '+json.dumps(provenance,sort_keys=True),
           '// Rasterized masks from Pillow bundled Aileron; no font engine at runtime.',
           'namespace {',f'constexpr unsigned long font_raw_size = {len(raw)};',
           'constexpr char font_base64[] =']
    encoded=base64.b64encode(compressed).decode('ascii')
    lines.extend(chr(34)+encoded[i:i+120]+chr(34) for i in range(0,len(encoded),120))
    lines.extend([';','} // namespace','// FONT_DATA_END'])
    s=path.read_text();a=s.index('// FONT_DATA_BEGIN');b=s.index('// FONT_DATA_END',a)+len('// FONT_DATA_END')
    path.write_text(s[:a]+'\n'.join(lines)+s[b:])
    print(json.dumps(provenance),'raw',len(raw),'compressed',len(compressed))


def camera_profile_probe(output):
    """Persist reproducible bitwise evidence for the pinned CPU dispatch profile."""
    import ctypes
    import torch
    fma = ctypes.CDLL('libm.so.6').fmaf
    fma.argtypes = [ctypes.c_float] * 3
    fma.restype = ctypes.c_float
    rng = np.random.default_rng(9177)
    cases = []
    for trial in range(20):
        for rows in range(3, 33):
            a = rng.standard_normal((rows, 3)).astype(np.float32)
            rotation = rng.standard_normal((3, 3)).astype(np.float32)
            expected = (torch.from_numpy(a) @ torch.from_numpy(rotation).T).numpy()
            actual = np.empty_like(expected)
            for i in range(rows):
                for j in range(3):
                    if rows <= 10:
                        products = a[i] * rotation[j]
                        actual[i,j] = (products[0] + products[2]) + products[1]
                    else:
                        value = 0.
                        for k in range(3):
                            value = fma(float(a[i,k]), float(rotation[j,k]), value)
                        actual[i,j] = value
            differences = int(np.count_nonzero(actual.view(np.uint32) != expected.view(np.uint32)))
            cases.append({'trial':trial, 'rows':rows, 'input':a.tolist(),
                          'rotation':rotation.tolist(), 'expected_bits':expected.view(np.uint32).tolist(),
                          'different_components':differences})
    report = {'seed':9177, 'torch':torch.__version__, 'torch_config':torch.__config__.show(),
              'matrix_cases':len(cases), 'different_components':sum(c['different_components'] for c in cases),
              'profile':'3..10: (p0+p2)+p1; >=11: sequential fmaf k=0,1,2', 'cases':cases}
    path = output / 'camera_profile_probe.json'
    path.write_text(json.dumps(report))
    assert report['different_components'] == 0, 'Pinned camera arithmetic profile changed; inspect ' + str(path)
    print('Camera probe:',len(cases),'matrices,',report['different_components'],'different components;',path)


def generate(reference,output):
    import torch
    import trimesh
    torch.set_num_threads(1)
    spec=importlib.util.spec_from_file_location('original_render',reference/'extreme_motion_retargeting/vis/render.py')
    r=importlib.util.module_from_spec(spec)
    import sys
    sys.modules[spec.name]=r;spec.loader.exec_module(r)
    output.mkdir(parents=True,exist_ok=True)
    meta={'pillow':PIL.__version__,'torch':torch.__version__,'trimesh':trimesh.__version__,
          'reference_sha256':hashlib.sha256(Path(spec.origin).read_bytes()).hexdigest(),'cases':[]}
    def image(name,im):
        path=output/(name+'.ppm')
        im=np.ascontiguousarray(im,dtype=np.uint8)
        path.write_bytes(f'P6\n{im.shape[1]} {im.shape[0]}\n255\n'.encode()+im.tobytes())
        return path.name
    def save(name,scene,camera,width=64,height=48,ssaa=1):
        im=scene.render(camera,width,height,ssaa)
        tensors=scene.render_tensor(camera,width,height).numpy()
        meta['cases'].append({'name':name,'file':image(name,im),'width':width,'height':height,'ssaa':ssaa,
                              'vertices':scene.vertices().tolist(),'faces':scene.num_faces,'meshes':scene.num_meshes,
                              'camera':{'rotation':camera.rotation.tolist(),'position':camera.position.tolist(),'fov_y':camera.fov_y,'near':camera.near},
                              'float_rgb':tensors.reshape(-1).tolist()})
    camera=r.Camera(np.eye(3),np.zeros(3),60,.1)
    tri=np.array([[-.8,-.6,2],[.8,-.6,2],[0,.7,2.]])
    faces=np.array([[0,1,2]])
    save('empty',r.Scene(background=(.1,.2,.3),device='cpu'),camera)
    s=r.Scene(ambient=1,diffuse=0,device='cpu');s.add_mesh(tri,faces,color=(1,0,0),smooth=False);s.add_mesh(tri,faces,color=(0,1,0));save('depth_tie',s,camera)
    s=r.Scene(ambient=1,diffuse=0,device='cpu');s.add_mesh(tri,faces,color=(0,0,1));s.add_mesh(tri*.75,faces,color=(1,0,0,.5));s.add_mesh(tri*.5,faces,color=(0,1,0,.25));save('transparent',s,camera)
    s=r.Scene(ambient=1,diffuse=0,device='cpu');s.add_mesh(tri,faces,color=(0,0,1));s.add_mesh(tri,faces,color=(1,0,0,.5));save('transparent_equal_depth',s,camera)
    near=tri.copy();near[0,2]=.05;s=r.Scene(device='cpu');s.add_mesh(near,faces);save('near_drop',s,camera)
    slant=tri.copy();slant[1,2]=3.;slant[2,2]=1.4
    s=r.Scene(ambient=1,diffuse=0,device='cpu');s.add_mesh(slant,faces,vertex_colors=np.eye(3));save('perspective',s,camera);save('perspective_ssaa',s,camera,ssaa=3)
    s=r.Scene(light_dir=(1,-2,-3),device='cpu');s.add_mesh(slant,faces,color=(.8,.6,.3),smooth=False);save('flat_light',s,camera)
    s=r.Scene(device='cpu');s.add_spheres([[-.4,0,2],[.4,0,2.5]],[.35,.5],color=[[.2,.7,.3],[.8,.1,.2]],subdivisions=1);save('spheres',s,camera,ssaa=2)
    s=r.Scene(device='cpu');s.add_segments([[-.6,-.4,2],[.4,-.3,2],[0,0,2]],[[.4,.3,2],[.4,.3,2.6],[0,0,2]],.045,sections=7,head=True);save('arrows',s,camera,ssaa=2)
    # Reduced collision-mesh regression: separate float32 products change the
    # winning face at supersample (58,63); Torch GEMM accumulates with FMA.
    edge_vertices=np.array([[.09771780669689178,-.3943788409233093,.03502402827143669],
        [.12173668295145035,-.4139772951602936,.03025035187602043],
        [.10878749936819077,-.40538373589515686,.0328587181866169],
        [.10878749936819077,-.40538373589515686,.0328587181866169],
        [.12173668295145035,-.4139772951602936,.03025035187602043],
        [.13424137234687805,-.4129434823989868,.08892372250556946]])
    edge_camera=r.Camera(np.array([[1,0,0],[0,-.2873478855663454,-.9578262852211513],[0,.9578262852211513,-.2873478855663454]]),
                         np.array([.125,-4.272870397928836,1.5368611193786508]),40,.05)
    s=r.Scene(ambient=1,diffuse=0,device='cpu')
    s.add_mesh(edge_vertices[:3],faces,color=(1,0,0),smooth=False)
    s.add_mesh(edge_vertices[3:],faces,color=(0,1,0),smooth=False)
    s.add_mesh(np.zeros((4,3)),np.empty((0,3),dtype=np.int64))
    assert s.render(edge_camera,128,96,1)[58,63].tolist() == [0,255,0]
    save('projection_small',s,edge_camera,ssaa=2)
    # Unreferenced vertices preserve the >=11-row GEMM dispatch of the robot
    # while keeping only two rendered triangles in this regression.
    s.add_mesh(np.zeros((1,3)),np.empty((0,3),dtype=np.int64))
    assert s.render(edge_camera,128,96,1)[58,63].tolist() == [255,0,0]
    save('projection_fma',s,edge_camera,ssaa=2)
    p=np.array([[-1,-2,-.5],[2,1,3],[.5,.2,1.]])
    cams=[r.look_at([1,2,3],[0,0,0]),r.look_at([0,0,2],[0,0,0]),r.frame_points(p,aspect=.7)]
    meta['camera_cases']=[{'rotation':c.rotation.tolist(),'position':c.position.tolist(),'fov_y':c.fov_y,'near':c.near,'project':c.project(p,80,60).tolist()} for c in cams]
    meta['bounds']=[r.bounding_sphere(p)[0].tolist(),r.bounding_sphere(p)[1]]
    base=np.zeros((36,180,3),np.uint8);base[:]=[37,109,211]
    text_cases=[('text14','AV fj Qp _Hello!',(6,6),14),('text16','frame 12: robot',(1,1),16),('text_clip','Crop negative',(-8,-5),14),('text_unicode','café ☃',(2,2),16),('text_lines','Line 1\nLine 2',(2,0),14)]
    meta['text_cases']=[]
    for name,text,xy,size in text_cases:
        meta['text_cases'].append({'name':name,'text':text,'xy':xy,'size':size,'file':image(name,r.draw_text(base,text,xy,color=(230,31,73),font_size=size))})
    a=np.full((23,65,3),[10,20,30],np.uint8);b=np.full((17,42,3),[200,150,80],np.uint8)
    image('panels',r.compose_panels([a,b,a],titles=['First','jQ',''],ncols=2))
    image('panels_no_titles',r.compose_panels([a,b],gap=3))
    camera_profile_probe(output)
    meta['camera_profile_probe'] = 'camera_profile_probe.json'
    (output/'oracle.json').write_text(json.dumps(meta))
    print('Wrote',len(meta['cases']),'render cases and',len(text_cases),'text cases to',output)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--embed-font',type=Path)
    args=parser.parse_args()
    if args.embed_font:embed_font(args.embed_font)
    if args.reference and args.output:generate(args.reference,args.output)
    elif not args.embed_font:parser.error('provide --reference and --output, or --embed-font')
