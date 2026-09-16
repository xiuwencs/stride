# Run in an open Vivado project after adding/importing the original STT IP.
# Regenerate rather than hand-editing generated XCI ports and model parameters.
set stride_root [file normalize [file join [file dirname [info script]] ..]]
set stride_update_src [file join $stride_root project_1.srcs sources_1 new stt_inband_update.v]
if {[llength [get_files -quiet *stt_inband_update.v]] == 0} {
    add_files -norecurse $stride_update_src
}
set stride_stt [get_ips STT]
set_property -dict [list \
    CONFIG.Memory_Type {True_Dual_Port_RAM} \
    CONFIG.Operating_Mode_A {NO_CHANGE} \
    CONFIG.Operating_Mode_B {NO_CHANGE} \
    CONFIG.Enable_A {Use_ENA_Pin} \
    CONFIG.Enable_B {Use_ENB_Pin} \
    CONFIG.Register_PortA_Output_of_Memory_Primitives {false} \
    CONFIG.Register_PortB_Output_of_Memory_Primitives {false} \
    CONFIG.Register_PortA_Output_of_Memory_Core {false} \
    CONFIG.Register_PortB_Output_of_Memory_Core {false}] $stride_stt
reset_target all $stride_stt
generate_target all $stride_stt
update_compile_order -fileset sources_1
