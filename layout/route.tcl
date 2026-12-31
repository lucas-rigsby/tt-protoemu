# detailed route of a cut layout. openroad -exit -threads 4 route.tcl; set IN (cut .odb) and OUT (path prefix)
read_db $::env(IN)
detailed_route -droute_end_iter 40 -or_seed 42 -verbose 1 -output_drc $::env(OUT).drc
write_db $::env(OUT)_routed.odb
write_def $::env(OUT)_routed.def
check_antennas
