# ============================================================================
# STRICE File-436 Demo
# run_436_demo.tcl
#
# Purpose:
#   Configure and launch the Vivado/XSim behavioral simulation for file 436.
#
# Prerequisite:
#   1. Restore/open the Vivado project first.
#   2. Generate:
#        demo_436/generated/generated_436_stimulus.vh
#
# Typical use from the repository root:
#
#   source project_3.tcl
#   source demo_436/run_436_demo.tcl
#
# Vivado version used by the released project: 2024.2
# ============================================================================

puts ""
puts "============================================================"
puts " STRICE File-436 Demo"
puts "============================================================"

# ----------------------------------------------------------------------------
# 1. Locate the demo directory automatically.
# ----------------------------------------------------------------------------
set demo_dir [file normalize [file dirname [info script]]]
set repo_dir [file normalize [file join $demo_dir ".."]]
set generated_dir [file normalize [file join $demo_dir "generated"]]
set stimulus_file [file normalize \
    [file join $generated_dir "generated_436_stimulus.vh"]]

puts "Repository directory : $repo_dir"
puts "Demo directory       : $demo_dir"
puts "Stimulus file        : $stimulus_file"

# ----------------------------------------------------------------------------
# 2. Make sure a Vivado project is already open.
# ----------------------------------------------------------------------------
if {[llength [get_projects -quiet]] == 0} {
    error "No Vivado project is open. Restore/open the project first, e.g. source project_3.tcl"
}

puts "Current project      : [get_property NAME [current_project]]"

# ----------------------------------------------------------------------------
# 3. Check that the generated file-436 stimulus exists.
# ----------------------------------------------------------------------------
if {![file exists $stimulus_file]} {
    error "File-436 stimulus was not found. Run demo_436/scripts/generate_tb.py first."
}

# ----------------------------------------------------------------------------
# 4. Obtain the simulation fileset.
# ----------------------------------------------------------------------------
set simset [get_filesets -quiet sim_1]

if {[llength $simset] == 0} {
    error "Simulation fileset 'sim_1' was not found in the current Vivado project."
}

# ----------------------------------------------------------------------------
# 5. Configure tb_main as the behavioral simulation top.
# ----------------------------------------------------------------------------
set_property top tb_main $simset

# Add demo_436/generated to the Verilog include search path so that tb_main.v
# can use:
#
#     `include "generated_436_stimulus.vh"
#
# Preserve any existing include directories and append the demo directory.
set old_include_dirs [get_property include_dirs $simset]

if {[lsearch -exact $old_include_dirs $generated_dir] < 0} {
    lappend old_include_dirs $generated_dir
}

set_property include_dirs $old_include_dirs $simset

# Refresh simulation compile order.
update_compile_order -fileset sim_1

puts "Simulation top       : tb_main"
puts "Include directory    : $generated_dir"

# ----------------------------------------------------------------------------
# 6. Set the XSim runtime.
#
# tb_main contains free-running clocks and currently has no $finish statement,
# therefore "run all" would not terminate by itself.
#
# 300 us covers the complete file-436 processing interval used by this demo
# while keeping the demo deterministic.
# ----------------------------------------------------------------------------
set_property xsim.simulate.runtime 300us $simset

puts "Simulation runtime   : 300 us"

# ----------------------------------------------------------------------------
# 7. Close an existing simulation session, if one is open, and launch a clean
#    behavioral simulation.
# ----------------------------------------------------------------------------
catch {close_sim -quiet}

puts ""
puts "Launching behavioral simulation..."
launch_simulation -simset sim_1 -mode behavioral

puts ""
puts "============================================================"
puts " File-436 simulation completed to the configured 300 us."
puts " Inspect the waveform and completion/status signals in XSim."
puts "============================================================"
