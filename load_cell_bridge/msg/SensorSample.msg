# One sample from one board.
#
# header.stamp is taken on the PC the moment the serial line finished
# parsing. Both boards are stamped from this same clock, which is what
# makes their readings comparable - the boards' own crystals drift
# relative to each other and to the PC.
#
# board_millis is the board's own millis() when it built the line, kept
# so drift between the two clocks stays measurable.
std_msgs/Header header

uint32 board_millis
bool   millis_valid

float32[] load_cells    # kilograms, NaN if that channel failed
float32[] encoders      # degrees, zero-referenced
