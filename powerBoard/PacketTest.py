
from AmmeterBoard import *

def got_packet(the_packet):
  print('Got packet ID: {} Command: {}'.format(packet.id, packet.command))

packet = Packet()
packet.register_callback(got_packet)

data = bytearray([255, 255, 1, 2, 37, 183])
packet.process_bytes(data)
