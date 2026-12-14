#!/usr/bin/env python3

'''
extract mavlink mission from log
'''
from argparse import ArgumentParser
parser = ArgumentParser(description=__doc__)
parser.add_argument("--output", default='mission.txt', help="output file")
parser.add_argument("logs", metavar="LOG", nargs="+")

args = parser.parse_args()

from pymavlink import mavutil, mavwp

parms = {}

# commands whose x/y are scaled by 1e7 in a MISSION_ITEM_INT although the
# MAVLink XML does not mark them hasLocation: ArduPilot stores
# NAV_CONTINUE_AND_CHANGE_ALT, NAV_GUIDED_ENABLE and DO_GO_AROUND as a
# Location (AP_Mission::stored_in_location), and common.xml says
# DO_SET_ACTUATOR carries actuator 5/6 scaled by 1e7
SCALED_COMMANDS_WITHOUT_HASLOCATION = (
    mavutil.mavlink.MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT,
    mavutil.mavlink.MAV_CMD_NAV_GUIDED_ENABLE,
    mavutil.mavlink.MAV_CMD_DO_GO_AROUND,
    187,  # MAV_CMD_DO_SET_ACTUATOR, not in older definitions
)

def mavmission(logfile):
    '''extract mavlink mission'''
    mlog = mavutil.mavlink_connection(filename)

    wp = mavwp.MAVWPLoader()

    num_wps = None
    while True:
        m = mlog.recv_match(type=['MISSION_ITEM','CMD','WAYPOINT','MISSION_ITEM_INT'])
        if m is None:
            break
        if m.get_type() == 'CMD':
            try:
                frame = m.Frame
            except AttributeError:
                print("Warning: assuming frame is GLOBAL_RELATIVE_ALT")
                frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
            num_wps = m.CTot
            m = mavutil.mavlink.MAVLink_mission_item_message(0,
                                                             0,
                                                             m.CNum,
                                                             frame,
                                                             m.CId,
                                                             0, 1,
                                                             m.Prm1, m.Prm2, m.Prm3, m.Prm4,
                                                             m.Lat, m.Lng, m.Alt)

        if m.get_type() == 'MISSION_ITEM_INT':
            # x/y are scaled by 1e7 for a location and for the commands
            # listed above; other commands carry plain values in x and y
            if (wp.is_location_command(m.command) or
                    m.command in SCALED_COMMANDS_WITHOUT_HASLOCATION):
                scale = 1.0e-7
            else:
                scale = 1
            m = mavutil.mavlink.MAVLink_mission_item_message(m.target_system,
                                                             m.target_component,
                                                             m.seq,
                                                             m.frame,
                                                             m.command,
                                                             m.current,
                                                             m.autocontinue,
                                                             m.param1,
                                                             m.param2,
                                                             m.param3,
                                                             m.param4,
                                                             m.x*scale,
                                                             m.y*scale,
                                                             m.z)
        if m.current >= 2:
            continue

        while m.seq > wp.count():
            print("Adding dummy WP %u" % wp.count())
            wp.set(m, wp.count())
        wp.set(m, m.seq)

    if num_wps is not None:
        while wp.count() > num_wps:
            wp.remove(wp.wp(wp.count() - 1))

    wp.save(args.output)
    print("Saved %u waypoints to %s" % (wp.count(), args.output))


total = 0.0
for filename in args.logs:
    mavmission(filename)
