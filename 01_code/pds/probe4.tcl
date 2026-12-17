puts "=== cfg_help noargs ==="
catch {cfg_help} e; puts $e
puts "=== cfg_help -help ==="
catch {cfg_help -help} e; puts $e
puts "=== cfg_program noargs ==="
catch {cfg_program} e; puts $e
puts "=== cfg_scan_chain noargs ==="
catch {cfg_scan_chain} e; puts $e
