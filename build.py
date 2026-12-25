from pathlib import Path
import base64,subprocess
p=Path('build-tools/package')
js=subprocess.check_output([str(p/'esbuild.exe'),'src/main.js','--bundle','--minify','--alias:three=./build-tools/package/build/three.module.js']).decode()
html=Path('src/template.html').read_text(encoding='utf8')
model=base64.b64encode(Path('assets/Xbot.glb').read_bytes()).decode()
Path('index.html').write_text(html.replace('/*LICENSE*/','/*'+(p/'LICENSE').read_text(encoding='utf8')+'*/').replace('/*APP*/',js).replace('MODEL_DATA',model),encoding='utf8')
