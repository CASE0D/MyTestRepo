# ============================================================================
# issp_cli.tcl  --  one-shot In-System Sources & Probes access from a shell
#
#   quartus_stp -t issp_cli.tcl list                  # show instances
#   quartus_stp -t issp_cli.tcl read  <index>         # probe value (hex)
#   quartus_stp -t issp_cli.tcl src   <index>         # source value (hex)
#   quartus_stp -t issp_cli.tcl write <index> <hex>   # set source (hex)
#
# Uses the JTAG-over-protocol cable if one is listed by jtagconfig,
# otherwise the first cable. Optional overrides:
#   export ISSP_HW="JTAG-over-protocol [...]"   (exact name from 'list')
#   export ISSP_DEV="@1: ..."                   (exact name from 'list')
# ============================================================================

set argv_   $quartus(args)
set cmd     [lindex $argv_ 0]
set idx     [lindex $argv_ 1]
set val     [lindex $argv_ 2]

proc usage {} {
    puts "usage: quartus_stp -t issp_cli.tcl list|read <i>|src <i>|write <i> <hex>"
    exit 1
}
if {$cmd eq ""} { usage }

# ---- pick cable ----
if {[info exists ::env(ISSP_HW)]} {
    set hw $::env(ISSP_HW)
} else {
    set hw ""
    foreach h [get_hardware_names] {
        if {[string match -nocase "*over-protocol*" $h]} { set hw $h; break }
    }
    if {$hw eq ""} { set hw [lindex [get_hardware_names] 0] }
}

# ---- pick device on that cable ----
if {[info exists ::env(ISSP_DEV)]} {
    set dev $::env(ISSP_DEV)
} else {
    set dev [lindex [get_device_names -hardware_name $hw] 0]
}

if {$cmd eq "list"} {
    puts "cables : [get_hardware_names]"
    puts "using  : $hw"
    puts "devices: [get_device_names -hardware_name $hw]"
    puts "using  : $dev"
    puts "instances {index source_width probe_width name}:"
    foreach i [get_insystem_source_probe_instance_info \
                   -device_name $dev -hardware_name $hw] {
        puts "  $i"
    }
    exit 0
}

if {$idx eq ""} { usage }

start_insystem_source_probe -device_name $dev -hardware_name $hw
switch -- $cmd {
    read  { puts [read_probe_data  -instance_index $idx -value_in_hex] }
    src   { puts [read_source_data -instance_index $idx -value_in_hex] }
    write {
        if {$val eq ""} { end_insystem_source_probe; usage }
        regsub {^0[xX]} $val {} val
        regsub -all {_} $val {} val
        write_source_data -instance_index $idx -value $val -value_in_hex
        puts "ok"
    }
    default { end_insystem_source_probe; usage }
}
end_insystem_source_probe