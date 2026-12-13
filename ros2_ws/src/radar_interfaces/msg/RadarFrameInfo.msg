# Timing for one radar frame, published beside its RadarScan.
# header.stamp equals the RadarScan's stamp (acquisition time unless the
# driver's stamp_source is 'receipt'); receipt_stamp is when the frame's
# last byte reached the host.

std_msgs/Header header

uint32 frame_number                 # firmware frame counter
uint32 time_cpu_cycles              # firmware cycle counter (wraps)
builtin_interfaces/Time receipt_stamp
uint32 frames_missed                # frame-number gap since previous frame
uint64 frames_missed_total          # since the driver's clock started
bool clock_reset                    # clock re-anchored (start or restart)
bool cycle_mismatch                 # cycle counter disagrees with the gap
uint32 num_detected_obj
uint32 packet_bytes
