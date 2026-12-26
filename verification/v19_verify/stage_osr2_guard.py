"""Create a separate 42 Hz OSR2 camera-start experiment. No programming."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import stage_osr2 as baseline
from stage_osr2 import OUT, NEW, CORE, BRIDGE, XYZ, MAC, patch, sha, check, prefix
from board19_pins import create, raw

TOP = "contest_board_v9.v"
INIT = "ov5640_dual_init_sync.v"
ROM = "ov5640_init_rom_v4.v"
GUARD = NEW/"osr2_init_guard_v19.vh"
PARENT = {TOP:"1389a1392d69dc67eb4c316faa8c3c6a4c7141e47e089fe79d2df06c4de4eb72",
          INIT:"8dff87cbf80b137540f7ad15438a8b587d830a3344e2dd18f11936b23b205484",
          ROM:"738babedbe7dde9404698d35c048b485f88f8d7cdf01d11bcdf84d5e3627d1ec"}
MODES = {2:0x300842,3:0x303714,4:0x303662,5:0x303713,
         9:0x303511,209:0x300842,259:0x310303}


def run_path(name):
    check(re.fullmatch(r"osr2_guard42_\d{8}_\d{6}_\d{6}_s[123]",name),"wrong Guard42 name")
    d = OUT/name
    check(d.resolve()==d,"indirect camera experiment")
    return d


def words(blob):
    table = re.findall(rb"9'd(\d+): data <= 24'h([0-9A-Fa-f]{6});",blob)
    check([int(i) for i,_ in table]==list(range(260)),"changed camera ROM depth")
    return [int(value,16) for _,value in table]


def terminal(sequence):
    registers = {}
    for value in sequence:
        if value==0x300882:
            registers.clear()
        registers[value>>8] = value&255
    return registers


def rom(blob):
    # Never write a new PLL selector until the final guarded write. Read
    # back /4 and x98 individually before moving to the final /3. ROM[1]
    # keeps the existing reset and delay. Wake is now outside the table.
    original = words(blob)
    for i,value in MODES.items():
        token = lambda v:f"9'd{i}: data <= 24'h{v:06X};".encode("ascii")
        blob = patch(blob,token(original[i]),token(value))
    current = words(blob)
    check(terminal(original)==terminal([*current,0x300802]) and
          [i for i,w in enumerate(current) if w==0x310303]==[259] and
          0x300802 not in current and current[:6]==[0x310311,0x300882,0x300842,0x303714,0x303662,0x303713],
          "clock ordering or final register map changed")
    return blob


def controller(data):
    body = patch(data,b"output reg        init_done,",b"output reg        init_done,\n    output reg startup_fault,")
    anchor = b"    reg [7:0]  got_rb;"
    body = patch(body,anchor,b"    reg [7:0]  got_rb, boot_actual;\n"+raw(GUARD))
    body = patch(body,b"st <= S_POR_WAIT; delay_cnt",b"startup_fault<=0; st <= S_POR_WAIT; delay_cnt")
    initial = b"""                S_AFTER_XFER: begin
                    if (phase == 4'd0) begin"""
    guarded = b"""                S_AFTER_XFER: begin
                    if (startup_rejected) begin
                        // Keep both sensors physically in reset until a fresh board reset.
                        // A late NACK on the other camera must revoke both ready flags.
                        startup_fault<=1; cam1_ok<=0; cam2_ok<=0; ae_locked<=0;
                        flip_verified<=0; init_done<=1; sync_err<=1; st<=S_DONE;
                        if (boot_mismatch || id_error) err_flags[3]<=1;
                        if (first_bad_bus==0) begin
                            first_bad_bus<=cur_bus;
                            first_bad_addr<=id_error && id_hi!=8'h56 ? 16'h300a:xfer_sub;
                            first_expected<=id_error ? (id_hi!=8'h56 ? 8'h56:8'h40):xfer_wdat;
                            first_actual<=id_error ? (id_hi!=8'h56 ? id_hi:id_lo):(last_nack || last_to ? 8'hff:boot_actual);
                        end
                    end else if (verify_after_write) begin
                        phase<=VERIFY_ROM; xfer_rd<=1; st<=S_XFER_STAT;
                    end else if (phase==VERIFY_ROM && rom_addr==2) begin
                        // Before touching PLL controls check PAD selected, bypass off.
                        phase<=PAD_CHECK; xfer_sub<=16'h3103; xfer_wdat<=0;
                        xfer_rd<=1; st<=S_XFER_STAT;
                    end else if (phase==PAD_CHECK) begin
                        phase<=PLL_CHECK; xfer_sub<=16'h3039; xfer_wdat<=0;
                        xfer_rd<=1; st<=S_XFER_STAT;
                    end else if (phase==WAKE_WRITE) begin
                        // Release both eyes consecutively, then read both mode bits.
                        if (cur_bus==1) begin cur_bus<=2; st<=S_XFER_STAT; end
                        else begin cur_bus<=1; phase<=WAKE_CHECK; xfer_rd<=1; st<=S_XFER_STAT; end
                    end else if (phase==WAKE_CHECK) begin
                        if (cur_bus==1) begin cur_bus<=2; st<=S_XFER_STAT; end
                        else begin delay_cnt<=0; st<=S_AE_SETTLE; end
                    end else if (phase == 4'd0) begin"""
    body = patch(body,initial,guarded)
    body = patch(body,b"end else if (phase == 4'd2) begin",b"""end else if (phase==2 || phase==VERIFY_ROM || phase==PLL_CHECK) begin
                        phase<=2;""")
    body = patch(body,b"if (phase == 4'd0)      id_hi",b"""if (boot_read) boot_actual <= rsp_rdata[7:0];
                    else if (phase == 4'd0)      id_hi""")
    body = patch(body,b"first_expected<=0; first_actual<=0;",b"first_expected<=0; first_actual<=0; boot_actual<=0;")
    return patch(body,b"delay_cnt <= 26'd0; st <= S_AE_SETTLE;",b"""phase<=WAKE_WRITE; cur_bus<=1; xfer_sub<=16'h3008;
                        xfer_wdat<=8'h02; xfer_rd<=0; st<=S_XFER_STAT;""")


def top(data):
    body = patch(data,b"reg [19:0] cam_por;",b"reg [19:0] cam_por;\n    wire camera_startup_fault;")
    body = patch(body,b"_reset = cam_por[19];",b"_reset = cam_por[19] && !camera_startup_fault;",2)
    return patch(body,b".err_flags(init_err_flags)",b".startup_fault(camera_startup_fault),.err_flags(init_err_flags)")


def source(d):
    files,old = baseline.source(d)
    check({name:sha(files[name]) for name in PARENT}==PARENT,"unexpected board revision")
    files[TOP],files[INIT],files[ROM] = top(files[TOP]),controller(files[INIT]),rom(files[ROM])
    hashes = {n:sha(b) for n,b in files.items()}
    check(set(hashes)==set(old["hdl"]) and {n for n in hashes if hashes[n]!=old["hdl"][n]}==set(PARENT),
          "unrelated FPGA source change")
    manifest = dict(old,hdl=hashes,generator=sha(raw(Path(__file__))),guard42=True,
                    unchanged_final_registers=True,base_generator=old["generator"],
                    initializers=PARENT,guard_source=sha(raw(GUARD)))
    return files,manifest


def verify(d):
    check(d==run_path(d.name),"Guard42 project mismatch")
    files,manifest = source(d)
    check(json.loads(raw(d/"assembly.json"))==manifest and
          {p.name:raw(p) for p in (d/"src").iterdir()}==files,"staged source changed")
    return manifest


def stage(seed):
    name = "osr2_guard42_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+f"_s{seed}"
    d = run_path(name)
    files,manifest = source(d)
    (d/"src").mkdir(parents=True)
    for n,b in files.items():
        create(d/"src"/n,b)
    create(d/"assembly.json",json.dumps(manifest,sort_keys=True,indent=2).encode("ascii"))
    verify(d)
    print(name)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--stage",type=int,required=True,choices=(1,2,3))
    stage(p.parse_args().stage)
