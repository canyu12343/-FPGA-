foreach c {cfg_scan_chain cfg_assign_file cfg_program cfg_verify cfg_reset_fpga cfg_add_device} {
  puts "=== $c ==="
  catch {$c -help} e; puts $e
}
