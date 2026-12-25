& ./build-tools/package/esbuild.exe experiments/burden.js --bundle --platform=node --alias:three=./build-tools/package/build/three.module.js --outfile=build-tools/burden.cjs
if ($LASTEXITCODE -eq 0) {node build-tools/burden.cjs}



