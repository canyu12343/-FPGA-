# Open only a real live stream. Never replace the system OpenCV installation.
param([switch]$Check,[switch]$Prepare,[switch]$Raw,[ValidateRange(0,7200)][int]$Seconds=0)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$homeDir="$root/.sim_out/v10"
$cv="$homeDir/osc9_gui"
$wheel="$homeDir/gui_wheel/opencv_python-4.10.0.84-cp37-abi3-win_amd64.whl"
$previous=$env:PYTHONPATH
Push-Location $root
try {
    if($Raw){
        if($Seconds -or $Check -or $Prepare){throw 'Raw preview runs until Esc'}
        python -s -B -X utf8 -u "$root/software/host_pc/geometry_v10/ethernet_view.py"
        if($LASTEXITCODE){throw 'Raw preview failed'}
        return
    }
    if($Prepare -and !(Test-Path "$cv/cv2/__init__.py")){
        if(!(Test-Path $wheel)){
            python -s -B -m pip --isolated download --no-deps --only-binary=:all: -d "$homeDir/gui_wheel" opencv-python==4.10.0.84
            if($LASTEXITCODE){throw 'GUI download failed'}
        }
        if((Get-FileHash -LiteralPath $wheel).Hash -ne '32DBBD94C26F611DC5CC6979E6B7AA1F55A64D6B463CC1DCD3C95505A63E48FE'){
            throw 'Unexpected GUI wheel, verify before install'
        }
        python -s -B -m pip --isolated install --no-index --no-compile --no-deps --target $cv $wheel
        if($LASTEXITCODE){throw 'GUI setup failed'}
    }
    $env:PYTHONPATH=$cv
    if($Prepare){
        & python -s -B -X utf8 "$root/software/host_pc/contest_native_v9.py" --build
        if($LASTEXITCODE){throw 'Native OSC9 input build failed'}
        & python -s -B -X utf8 "$root/software/host_pc/geometry_v10/input_v10.py" --build
        if($LASTEXITCODE){throw 'Local span validator build failed'}
    }
    $test="import sys,cv2,pathlib; sys.path.insert(0,'software/host_pc'); import contest_station_v9,contest_native_v9; contest_native_v9.library(); assert pathlib.Path(cv2.__file__).resolve().is_relative_to(pathlib.Path(sys.argv[1]).resolve()) and 'WIN32UI' in cv2.getBuildInformation(); print('OSC9 GUI ready',cv2.__version__)"
    python -s -B -X utf8 -c $test $cv
    if($LASTEXITCODE){throw 'Check failed. Use -Prepare -Check for a project-only install.'}
    if(!$Check){
        python -s -B -X utf8 -u "$root/software/host_pc/contest_station_v9.py" --buffered --seconds $Seconds
        if($LASTEXITCODE){throw 'OSC9 session incomplete. Review the session receipt.'}
    }
} finally {
    $env:PYTHONPATH=$previous
    Pop-Location
}
