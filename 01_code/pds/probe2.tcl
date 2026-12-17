set names {}
foreach c [info commands] {
  if {[string match "*cable*" $c] || [string match "*program*" $c] || [string match "*device*" $c] || [string match "*chain*" $c] || [string match "*bit*" $c] || [string match "*down*" $c] || [string match "*cfg*" $c] || [string match "*flash*" $c]} { lappend names $c }
}
puts "MATCHED: $names"
puts "NCMD: [llength [info commands]]"
