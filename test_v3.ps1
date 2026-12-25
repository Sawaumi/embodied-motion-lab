& ./build-tools/package/esbuild.exe experiments/v3.js --bundle --platform=node --alias:three=./build-tools/package/build/three.module.js --outfile=build-tools/check3.cjs
if ($LASTEXITCODE -eq 0) {node build-tools/check3.cjs}

