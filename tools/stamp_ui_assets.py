#!/usr/bin/env python3
"""Fingerprint static CSS/JS references and stamp the browser build ID."""
import argparse
import hashlib,json,re
from pathlib import Path
root=Path(__file__).resolve().parent.parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--check',action='store_true',help='Fail if references need updating, without writing files')
args=parser.parse_args()
# What LiftLab ships with (defaults/README.md), but for the programs and the maps, which the pages fetch (of the maps, their list is here): in one script, as the pages
# need it before anything else.
defaults=root/'defaults'
read=lambda f:json.loads((defaults/f).read_text())
packed={'layouts':{k:read(f'layouts/{k}.json') for k in read('index.json')['layouts']},'hardware':read('hardware.json'),'settings':read('settings.json'),'site':read('site.json'),'viewButtons':read('view-buttons.json'),'daylight':read('daylight.json'),'jobs':read('jobs.json'),
        'maps':[{**m,'v':hashlib.sha256((defaults/f"maps/{m['id']}.liftlab-map.json").read_bytes()).hexdigest()[:10]} for m in read('index.json').get('maps',[])],
        **{as_:{k:v for k,v in read('programs/'+read('index.json')[of]+'.json').items() if k!='bench'} for as_,of in (('program','design'),('driving','drive'))},
        'layoutPrograms':{p:{k:v for k,v in read(f'programs/{p}.json').items() if k!='bench'} for p in sorted({read(f'layouts/{k}.json').get('program') for k in read('index.json')['layouts']}-{None})},
        'types':{k:{i:read(f'types/{k}/{i}.json') for i in ids} for k,ids in read('types/index.json').items()}}
data=root/'js/defaults-data.js'
data_new='// Made from defaults/ by tools/stamp_ui_assets.py: change it there.\nconst LL_DEFAULTS = '+json.dumps(packed,ensure_ascii=False,separators=(',',':'))+';\nif (typeof module !== \'undefined\') module.exports = LL_DEFAULTS;\n'
if args.check:
    if not data.exists() or data.read_text()!=data_new: parser.exit(1,'js/defaults-data.js is older than defaults/. Run python3 tools/stamp_ui_assets.py\n')
else: data.write_text(data_new)
index=root/'index.html'
style=root/'css/style.css'
original_css=style.read_text()
css=original_css
css=re.sub(r'url\("([^"?]+\.css)(?:\?[^"]*)?"\)',lambda m:'url("'+m[1]+'?v='+hashlib.sha256((style.parent/m[1]).read_bytes()).hexdigest()[:10]+'")',css)
def reference(match):
    path=match[2]
    target=root/path
    if path=='css/style.css':
        content=b''.join(css.encode() if p==style else p.read_bytes() for p in sorted((root/'css').glob('*.css')))
    else:content=target.read_bytes()
    version=hashlib.sha256(content).hexdigest()[:10]
    return match[1]+path+'?v='+version+match[3]
stamp=lambda t:re.sub(r'((?:src|href)=")((?:js|css)/[^"?]+)(?:\?[^\"]*)?(\")',reference,t)
# Room Survey's pages (survey/) name their own files, and LiftLab's stylesheets, from their folder.
def survey_reference(match):
    version=hashlib.sha256((root/'survey'/match[2]).read_bytes()).hexdigest()[:10]
    return match[1]+match[2]+'?v='+version+match[3]
survey_stamp=lambda t:re.sub(r'((?:src|href)=")([^":?]+\.(?:js|css))(?:\?[^\"]*)?(\")',survey_reference,t)
pages={p:p.read_text() for p in [index, root/'fc-lab.html', root/'fc-ide.html', root/'move.html'] if p.exists()}
stamped={p:stamp(t) for p,t in pages.items()}
survey={p:p.read_text() for p in [root/'survey/index.html', root/'survey/target.html'] if p.exists()}
pages.update(survey)
stamped.update({p:survey_stamp(t) for p,t in survey.items()})

# Include the HTML and its versioned assets. Use a fixed placeholder where the ID itself is displayed
# so stamping the same build again yields the same ID.
build_label = re.compile(r'(<small\b[^>]*\bdata-liftlab-build>)[^<]*(</small>)')
digest = hashlib.sha256()
for page, content in stamped.items():
    digest.update(str(page.relative_to(root)).encode('utf-8') + b'\0')
    digest.update(build_label.sub(r'\g<1>Build\g<2>', content).encode('utf-8') + b'\0')
build_id = digest.hexdigest()[:10]
stamped = {
    page: build_label.sub(rf'\g<1>Build {build_id}\g<2>', content)
    for page, content in stamped.items()
}
if args.check:
    if css!=original_css or any(stamped[p]!=pages[p] for p in pages):
        parser.exit(1,'UI asset fingerprints or build ID are stale. Run python3 tools/stamp_ui_assets.py\n')
    print(f'UI asset fingerprints match build {build_id}')
else:
    style.write_text(css)
    for p,t in stamped.items(): p.write_text(t)
    print(f'UI asset fingerprints updated to build {build_id}')
