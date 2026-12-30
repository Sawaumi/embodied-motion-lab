from pathlib import Path
import base64,subprocess
import sys
v10='--v10' in sys.argv
v9=v10 or '--v9' in sys.argv
v8=v9 or '--v8' in sys.argv
v7=v8 or '--v7' in sys.argv
v6=v7 or '--v6' in sys.argv
v5=v6 or '--v5' in sys.argv
v4=v5 or '--v4' in sys.argv
p=Path('build-tools/package')
js=subprocess.check_output([str(p/'esbuild.exe'),'src/v3.js','--bundle','--minify','--define:TURNING='+str(v10).lower(),'--define:ROUTE='+str(v9).lower(),'--define:GRASP='+str(v8).lower(),'--define:WHOLE='+str(v7).lower(),'--define:EMBODIED='+str(v6).lower(),'--define:PURSUIT='+str(v5).lower(),'--define:CONTINUOUS='+str(v4).lower(),'--alias:three=./build-tools/package/build/three.module.js']).decode()
html=Path('src/v3.html').read_text(encoding='utf8')
model=base64.b64encode(Path('assets/Xbot.glb').read_bytes()).decode()
if v4:
    html=html.replace('追球与支撑','连续步态').replace('03</','04</')
    html=html.replace('value="cruise">远离','value="cruise">慢走 0.26 m/s</option><option value="brisk">正常走 0.80 m/s</option><option value="rapid">快走 1.75 m/s')
    html=html.replace('<button id="view">','<button id="live" class="active">自由拖球</button><button id="view">')
    html=html.replace('</style>',Path('src/live.css').read_text('utf8')+'</style>')
    a=html.index('<option',html.index('id="policy"'))
    b=html.index('</select>',a)
    html=html[:a]+'<option value="auto" selected>自适应步态</option><option value="alternative">备选步幅</option><option value="reference">旧版对照</option><option value="prototype">平足</option><option value="roll">滚动接触</option><option value="fluid">滚动与压力优化</option><option value="long">原大步</option><option value="vault">大步 · 支撑腿摆越</option><option value="compact">收臂</option>'+html[b:]
    html=html.replace('等高模型规划 · 变高模型复核','前向球速 · 侧摆与起伏取第 1–6 秒 · 单步按匀速段前向间距估算').replace('跟随决策','步态方案')
if v9:
    html=html.replace('</style>',Path('src/route.css').read_text('utf8')+'</style>')
if v10:
    html=html.replace('</style>',Path('src/turn.css').read_text('utf8')+'</style>')
Path('v10.html' if v10 else 'v9.html' if v9 else 'v8.html' if v8 else 'v7.html' if v7 else 'v6.html' if v6 else 'v5.html' if v5 else 'v4.html' if v4 else 'v3.html').write_text(html.replace('/*LICENSE*/','/*'+(p/'LICENSE').read_text(encoding='utf8')+'*/').replace('/*APP*/',js).replace('MODEL_DATA',model),encoding='utf8')


