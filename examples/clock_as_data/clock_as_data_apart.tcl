read_liberty clock_as_data.lib
read_verilog clock_as_data.v
link_design top
create_clock -name slow -period 4 [get_ports slow_clk]
create_clock -name fast -period 1.5 [get_ports fast_clk]
set_clock_groups -asynchronous -group {slow} -group {fast}
report_checks -path_delay max -to a/D -digits 4
report_checks -path_delay min -to a/D -digits 4
