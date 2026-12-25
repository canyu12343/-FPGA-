# 1280x720 identity-only transport profile. Never use it as an optical calibration.
function Set-V9IdentityGridSnapshot([string]$Path) {
    $base=(Resolve-Path -LiteralPath $Path).Path
    if($base -notmatch '[\\/]\.sim_out[\\/](pds_v9|v9)[\\/][^\\/]+[\\/]src$'){throw "Snapshot expected"}
    $top="$base/fpga_sys/stereo_vision_top.v"
    $cfg=if(Test-Path -LiteralPath "$base/production_config_v7.json"){"$base/production_config_v7.json"}else{"$base/docs/v7_verify/production_config_v7.json"}
    $parameters=Get-Content $cfg -Raw|ConvertFrom-Json
    if($parameters.IMG_W -ne 1280 -or $parameters.IMG_H -ne 720 -or $parameters.DMAX -ne 96 -or $parameters.USE_REMAP_SCHED -ne 1 -or $parameters.ENABLE_V5_CTRL -ne 1){throw 'Wrong profile'}
    $body=Get-Content -LiteralPath $top -Raw
    $values=[ordered]@{
        "GRID_VERIFY_V9      = 0"="GRID_VERIFY_V9      = 1"
        "GRID_CRC32_V9= 32'd0"="GRID_CRC32_V9= 32'h5a0a959d"
        "GRID_ID_V9   = 32'd0"="GRID_ID_V9   = 32'h06000001"
        "GRID_EPOCH_V9= 16'd0"="GRID_EPOCH_V9= 16'd1"
    }
    foreach($row in $values.GetEnumerator()){
        if(!$body.Contains($row.Key)){throw "Missing parameter $($row.Key)"}
        $body=$body.Replace($row.Key,$row.Value)
    }
    Set-Content -LiteralPath $top -Value $body -Encoding utf8NoBOM -NoNewline
    $cpp="$base/docs/v7_verify/sim_720p_verilator_v7.cpp"
    if(Test-Path -LiteralPath $cpp){
        $body=Get-Content -LiteralPath $cpp -Raw
        $hook='    delete[] lut_raw;'
        $after=@"
    delete[] lut_raw;
    int installedCycles=0;
    while (!dut->grid_committed_v9 && installedCycles < 5000 && !dut->grid_fault_v9) {
        tick(); ++installedCycles;
    }
    if(!dut->grid_installed_v9 || !dut->grid_committed_v9 || dut->grid_fault_v9) {
        printf("FAIL grid verification after %d cycles\n",installedCycles);
        dut->final(); delete dut; return 2;
    }
    printf("grid=identity epoch=1 crc=5a0a959d verified=1 commit_wait=%d\n",installedCycles);
"@
        if(!$body.Contains($hook) -or !$body.Contains('dut->in_cfg_epoch = f;') -or !$body.Contains('dut->out_cfg_epoch!=f')){throw 'Missing scoreboard hook'}
        $body=$body.Replace($hook,$after).Replace('0x06100720','0x06000001').Replace('dut->in_cfg_epoch = f;','dut->in_cfg_epoch = 1;').Replace('dut->out_cfg_epoch!=f','dut->out_cfg_epoch!=1')
        $body=$body.Replace('!dut->out_generation_id;', '!dut->out_generation_id && dut->grid_installed_v9 && !dut->grid_fault_v9;')
        Set-Content -LiteralPath $cpp -Value $body -Encoding utf8NoBOM -NoNewline
    } else {
        $pathTcl="$base/build_v7.tcl"
        $body=Get-Content -LiteralPath $pathTcl -Raw
        $sys=$base.Replace('\','/')+'/fpga_sys/'
        $hook='add_design {'+$sys+'stereo_vision_top.v}'
        if(!$body.Contains($hook) -or $body.Contains('grid_commit_v9.v')){throw 'Check TCL files'}
        $extra='add_design {'+$sys+'grid_commit_v9.v}'
        $body=$body.Replace($hook, $extra+[Environment]::NewLine+$hook)
        Set-Content -LiteralPath $pathTcl -Value $body -NoNewline -Encoding ascii
    }
}
