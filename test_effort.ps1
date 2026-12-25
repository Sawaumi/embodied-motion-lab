& ./build-tools/package/esbuild.exe experiments/effort.js --bundle --platform=node --alias:three=./build-tools/package/build/three.module.js --outfile=build-tools/effort.cjs
if ($LASTEXITCODE -eq 0) {node build-tools/effort.cjs}


