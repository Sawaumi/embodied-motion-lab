param([ValidateSet('v3','joint','effort','burden','comparison','sensitivity','vertical','ground','follow','terminal','stride','pressure','vault','adaptive','chase','support','momentum','v5','v6','v7','interrupt','tasks','comfort','stride7','grasp','route','gait','turn','interaction','horizon','pursuit')][string]$Name)
$bundle = Join-Path $env:TEMP ("walk-" + [guid]::NewGuid() + ".cjs")
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
    & ./build-tools/package/esbuild.exe "experiments/$Name.js" --bundle --platform=node --alias:three=./build-tools/package/build/three.module.js "--outfile=$bundle"
    if ($LASTEXITCODE) { throw "$Name build failed" }
    node $bundle
    if ($LASTEXITCODE) { throw "$Name tests failed" }
} finally {
    Pop-Location
    Remove-Item -LiteralPath $bundle -ErrorAction SilentlyContinue
}

