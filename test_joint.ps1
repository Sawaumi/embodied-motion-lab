& ./build-tools/package/esbuild.exe experiments/joint.js --bundle --platform=node --alias:three=./build-tools/package/build/three.module.js --outfile=build-tools/joint.cjs
if ($LASTEXITCODE -eq 0) {node build-tools/joint.cjs}


