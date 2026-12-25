$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$out=".sim_out/v7/io_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -Type Directory -Path $out | Out-Null
foreach($t in 'board','uart'){
    $script=if($t -eq 'uart'){'verification/board_test_kit/05_offline_heavy_runs/build_dual_uart_v7.tcl'}else{'hardware/pds_championship/build_v7.tcl'}
    $top=if($t -eq 'uart'){'dual_uart_v7'}else{'stereo_board_v7'}
    $files=(Get-Content $script | Where-Object {$_ -match 'add_design \{'} | ForEach-Object {($_ -split '[{}]')[1]})
    & iverilog -g2012 -s $top -t null @files
    if($LASTEXITCODE){throw "$top failed"}
}
& iverilog -g2012 -s tb_diag_v7 -o "$out/diag.vvp" verification/v7_verify/tb_diag_v7.sv @files
if($LASTEXITCODE){throw 'diag build'}
& vvp "$out/diag.vvp" > "$out/diag.log"
if($LASTEXITCODE){throw 'diag run'}
& python -X utf8 -s -B verification/v7_verify/test_diag.py "$out/diag.log"
if($LASTEXITCODE){throw 'codec failed'}
& iverilog -g2012 -s tb_dma_v7 -o "$out/dma.vvp" hardware/fpga_sys/row_sender_v7.v hardware/fpga_sys/udp_v5_framer.v hardware/fpga_sys/frame_dma_v7.v verification/v7_verify/tb_dma_v7.sv
if($LASTEXITCODE){throw 'dma build'}
& vvp "$out/dma.vvp" > "$out/dma.log"
if($LASTEXITCODE){throw 'dma run'}
& python -X utf8 -s -B verification/v7_verify/test_dma.py "$out/dma.log"
if($LASTEXITCODE){throw 'payload check'}

& vvp "$out/dma.vvp" +hold > "$out/hold.log"
if($LASTEXITCODE){throw 'dma run'}
& python -X utf8 -s -B verification/v7_verify/test_dma.py "$out/hold.log" hold
if($LASTEXITCODE){throw 'payload check'}
& python -X utf8 -s -B verification/v7_verify/test_live.py "$out/hold.log"
if($LASTEXITCODE){throw 'live client failed'}
& iverilog -g2012 -s tb_port_v7 -o "$out/port.vvp" hardware/fpga_sys/ddr_port_v7.v verification/v7_verify/tb_port_v7.sv
if($LASTEXITCODE){throw 'DDR port build'}
& vvp "$out/port.vvp"
if($LASTEXITCODE){throw 'DDR port test'}
& iverilog -g2012 -s tb_egress_v7 -o "$out/egress.vvp" hardware/fpga_sys/row_sender_v7.v hardware/fpga_sys/udp_v5_framer.v hardware/fpga_sys/frame_dma_v7.v hardware/fpga_sys/ddr_port_v7.v hardware/fpga_sys/stereo_egress_v7.v verification/v7_verify/tb_egress_v7.sv
if($LASTEXITCODE){throw 'egress build'}
& vvp "$out/egress.vvp" > "$out/egress.log"
if($LASTEXITCODE){throw 'egress run'}
& python -X utf8 -s -B verification/v7_verify/test_dma.py "$out/egress.log" hold
if($LASTEXITCODE){throw 'egress protocol'}
& iverilog -g2012 -s tb_preview_v7 -o "$out/preview.vvp" hardware/fpga_sys/hdmi_preview_v7.v verification/v7_verify/tb_preview_v7.sv
if($LASTEXITCODE){throw 'preview build'}
& vvp "$out/preview.vvp"
if($LASTEXITCODE){throw 'preview run'}
& iverilog -g2012 -s tb_feedback_v7 -o "$out/fb.vvp" hardware/fpga_core/sgm_feedback_v6.v verification/v7_verify/tb_feedback_v7.sv
if($LASTEXITCODE){throw 'feedback build'}
& vvp "$out/fb.vvp"
if($LASTEXITCODE){throw 'feedback test'}
