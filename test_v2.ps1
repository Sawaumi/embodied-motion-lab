& ./build-tools/package/esbuild.exe experiments/v2.js --bundle --platform=node --alias:three=./build-tools/package/build/three.module.js --outfile=build-tools/check.cjs
if ($LASTEXITCODE -eq 0) {node build-tools/check.cjs}
