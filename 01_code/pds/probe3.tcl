puts "=== scan_chain ==="
catch {cfg_help cfg_scan_chain} e; puts $e
puts "=== assign_file ==="
catch {cfg_help cfg_assign_file} e; puts $e
puts "=== program ==="
catch {cfg_help cfg_program} e; puts $e
puts "=== reset_fpga ==="
catch {cfg_help cfg_reset_fpga} e; puts $e
