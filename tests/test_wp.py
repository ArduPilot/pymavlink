#!/usr/bin/env python3

"""
regression tests for mavwp.py
"""

import contextlib
import unittest
from unittest import mock
import os
import math
import subprocess
import tempfile
import json
from importlib.resources import files as importlib_files
import sys

os.environ["MAVLINK20"] = "1"

from pymavlink import mavwp
from pymavlink import mavutil

class MAVWPTest(unittest.TestCase):

    """
    Class to test mavwp
    """

    def __init__(self, *args, **kwargs):
        """Constructor, set up some data that is reused in many tests"""
        super(MAVWPTest, self).__init__(*args, **kwargs)

    def makewp(self, seq):
        return mavutil.mavlink.MAVLink_mission_item_int_message(
            1, # wp.target_system,
            1, # wp.target_component,
            0, # wp.seq,
            0, # wp.frame,
            0, # wp.command,
            0, # wp.current,
            1, # wp.autocontinue,
            0, # wp.param1,
            0, # wp.param2,
            0, # wp.param3,
            0, # wp.param4,
            0, # int(wp.x*1.0e7),
            0, # int(wp.y*1.0e7),
            seq, # wp.z
        )

    def make_wps(self):
        # create waypoints
        count = 4
        waypoints = []
        for i in range(count):
            waypoints.append(self.makewp(i))

        return waypoints

    def test_add_remove(self):
        """Test we can add/remove waypoints to/from mavwp"""
        loader = mavwp.MAVWPLoader()
        self.assertEqual(loader.mav_mission_type(),
                         mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

        waypoints = self.make_wps()

        # make sure basic addition works
        for i in range(len(waypoints)):
            self.assertEqual(loader.count(), i)
            loader.add(waypoints[i])
            self.assertEqual(loader.count(), i+1)

        self.assertEqual(loader.wp(0).seq, 0)
        self.assertEqual(loader.wp(1).seq, 1)
        self.assertEqual(loader.wp(2).seq, 2)
        self.assertEqual(loader.wp(0).z, 0)
        self.assertEqual(loader.wp(1).z, 1)
        self.assertEqual(loader.wp(2).z, 2)
        # short test for the new item() method:
        self.assertEqual(loader.item(0).z, 0)
        self.assertEqual(loader.item(1).z, 1)
        self.assertEqual(loader.item(2).z, 2)


        # remove a middle one, make sure things get renumbered
        loader.remove(waypoints[0])
        self.assertEqual(loader.wp(0).seq, 0)
        self.assertEqual(loader.wp(1).seq, 1)
        self.assertEqual(loader.wp(2).seq, 2)
        self.assertEqual(loader.wp(0).z, 1)
        self.assertEqual(loader.wp(1).z, 2)
        self.assertEqual(loader.wp(2).z, 3)

        loader.clear()
        self.assertEqual(loader.count(), 0)

    def test_insert(self):
        """Test we can insert waypoints into mavwp"""
        loader = mavwp.MAVWPLoader()
        waypoints = self.make_wps()

        loader.add(waypoints[0])
        loader.add(waypoints[2])
        self.assertEqual(loader.wp(0).seq, 0)
        self.assertEqual(loader.wp(1).seq, 1)
        self.assertEqual(loader.wp(0).z, 0)
        self.assertEqual(loader.wp(1).z, 2)
        loader.insert(1, waypoints[3])
        self.assertEqual(loader.count(), 3)
        self.assertEqual(loader.wp(0).seq, 0)
        self.assertEqual(loader.wp(1).seq, 1)
        self.assertEqual(loader.wp(2).seq, 2)
        self.assertEqual(loader.wp(0).z, 0)
        self.assertEqual(loader.wp(1).z, 3)
        self.assertEqual(loader.wp(2).z, 2)

    def test_set(self):
        """Test we set waypoints in mavwp"""
        loader = mavwp.MAVWPLoader()
        waypoints = self.make_wps()

        loader.add(waypoints[0])
        loader.add(waypoints[2])
        self.assertEqual(loader.wp(0).seq, 0)
        self.assertEqual(loader.wp(1).seq, 1)
        self.assertEqual(loader.wp(0).z, 0)
        self.assertEqual(loader.wp(1).z, 2)
        loader.set(waypoints[3], 1)
        self.assertEqual(loader.count(), 2)
        self.assertEqual(loader.wp(0).seq, 0)
        self.assertEqual(loader.wp(1).seq, 1)
        self.assertEqual(loader.wp(0).z, 0)
        self.assertEqual(loader.wp(1).z, 3)

        # setting at the end of the list extends the list:
        loader.set(waypoints[1], 2)

    def test_add_latlonalt(self):
        '''test add_latlonalt method'''
        loader = mavwp.MAVWPLoader()
        waypoints = self.make_wps()

        loader.add(waypoints[0])
        loader.add(waypoints[2])

        loader.add_latlonalt(5, 6, 7, terrain_alt=True)
        loader.add_latlonalt(10, 11, 12, terrain_alt=False)

        wp1 = loader.wp(2)
        self.assertEqual(wp1.x, 5)
        self.assertEqual(wp1.y, 6)
        self.assertEqual(wp1.z, 7)
        self.assertEqual(wp1.frame, mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT)

        wp1 = loader.wp(3)
        self.assertEqual(wp1.x, 10)
        self.assertEqual(wp1.y, 11)
        self.assertEqual(wp1.z, 12)
        self.assertEqual(wp1.frame, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)

    def test_save(self):
        '''test load/save in default format'''
        loader = mavwp.MAVWPLoader()
        waypoints = self.make_wps()
        for wp in waypoints:
            loader.add(wp)

        outfile = "test_wp-wp.txt"
        loader.save(outfile)

        loader2 = mavwp.MAVWPLoader()
        loader2.load(outfile)

        outfile2 = "test_wp-wp2.txt"
        loader.save(outfile2)

        self.assertEqual(loader.count(), loader2.count())

        for i in range(loader.count()):
            self.assertEqual(loader.wp(i).z, loader2.wp(i).z)

    def test_save_nan_yaw(self):
        '''Write an unspecified yaw as NaN, the spelling Mission Planner reads.'''
        loader = mavwp.MAVWPLoader()
        for yaw in (float('nan'), 90.0):
            loader.add(mavutil.mavlink.MAVLink_mission_item_message(
                1, 1, 0, 3, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                0, 1, 0.0, 0.0, 0.0, yaw, 47.0, 8.0, 50.0))

        with tempfile.TemporaryDirectory() as directory:
            filename = os.path.join(directory, 'mission.waypoints')
            loader.save(filename)
            with open(filename) as stream:
                rows = [line.split('\t') for line in stream.read().splitlines()[1:]]
            self.assertEqual([row[7] for row in rows], ['NaN', '90.000000'])
            loaded = mavwp.MAVWPLoader()
            loaded.load(filename)
            self.assertTrue(math.isnan(loaded.wp(0).param4))
            self.assertEqual(loaded.wp(1).param4, 90.0)

    def plan_filepath(self):
        return importlib_files(__spec__.parent).joinpath("mission.plan")

    def write_plan(self, directory, mission_items):
        '''write a plan file holding mission_items, returns its path'''
        with open(self.plan_filepath()) as f:
            plan = json.load(f)
        plan["mission"]["items"] = mission_items
        filename = os.path.join(directory, "test.plan")
        with open(filename, "w") as f:
            json.dump(plan, f)
        return filename

    def test_non_ascii_comments(self):
        """Test that UTF-8 comments can be loaded and saved with any default encoding"""
        comment = "2号機 測定 25°C"
        with tempfile.TemporaryDirectory() as directory:
            filename = os.path.join(directory, "mission.txt")
            with open(filename, "wb") as f:
                f.write(("QGC WPL 110\n# %s\n0\t1\t0\t16\t0\t0\t0\t0\t-35.363262\t149.165237\t584\t1\n"
                         % comment).encode("utf-8"))

            loader = mavwp.MAVWPLoader()
            self.assertEqual(loader.load(filename), 1)
            self.assertEqual(loader.wp(0).comment.strip(), comment)

            loader.save(filename)
            with open(filename, "rb") as f:
                self.assertIn(("# %s" % comment).encode("utf-8"), f.read())

    def test_non_ascii_error_message(self):
        """Test that the error for a rejected file can be printed"""
        plan = '{"fileType": "Plan", "mission": {"version": %s, "items": [{"type": %s}]}}'
        for text in "測定", plan % ('"測定"', '"SimpleItem"'), plan % ("2", '"測定"'):
            with self.subTest(text=text), tempfile.TemporaryDirectory() as directory:
                filename = os.path.join(directory, "mission.txt")
                with open(filename, "wb") as f:
                    f.write(text.encode("utf-8"))

                with self.assertRaises(mavwp.MAVWPError) as context:
                    mavwp.MAVWPLoader().load(filename)
                str(context.exception).encode("cp1252")

    def test_load_plan(self):
        '''test loading the mission from a QGroundControl .plan file'''
        loader = mavwp.MAVWPLoader()
        self.assertEqual(loader.load(self.plan_filepath()), 6)

        # the planned home position becomes item 0, as in QGC WPL files
        home = loader.wp(0)
        self.assertEqual(home.command, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT)
        self.assertEqual(home.frame, mavutil.mavlink.MAV_FRAME_GLOBAL)
        self.assertEqual(home.current, 1)
        self.assertEqual((home.x, home.y, home.z), (-35.3632, 149.1652, 584))

        takeoff = loader.wp(1)
        self.assertEqual(takeoff.seq, 1)
        self.assertEqual(takeoff.command, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF)
        self.assertEqual(takeoff.frame, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)
        self.assertEqual(takeoff.current, 0)
        self.assertEqual(takeoff.autocontinue, 1)
        self.assertEqual((takeoff.x, takeoff.y, takeoff.z), (-35.3625, 149.1652, 30))
        # a null param is NaN
        self.assertTrue(math.isnan(takeoff.param4))

        waypoint = loader.wp(3)
        self.assertEqual(waypoint.frame, mavutil.mavlink.MAV_FRAME_GLOBAL)
        self.assertEqual((waypoint.param1, waypoint.param4, waypoint.z), (5, 90, 640))

        do_jump = loader.wp(4)
        self.assertEqual(do_jump.command, mavutil.mavlink.MAV_CMD_DO_JUMP)
        self.assertEqual((do_jump.param1, do_jump.param2), (2, 3))
        self.assertEqual(loader.wp(5).command, mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH)

    def test_load_plan_do_jump_id(self):
        '''a DO_JUMP in a plan file targets a doJumpId, which need not be
        the sequence number'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        items = []
        for (jump_id, command, param1) in [(10, WP, 0),
                                           (20, WP, 0),
                                           (30, mavutil.mavlink.MAV_CMD_DO_JUMP, 20)]:
            items.append({"autoContinue": True, "command": command, "doJumpId": jump_id,
                          "frame": 3, "params": [param1, 1, 0, 0, -35.36, 149.16, 50],
                          "type": "SimpleItem"})
        loader = mavwp.MAVWPLoader()
        with tempfile.TemporaryDirectory() as directory:
            loader.load(self.write_plan(directory, items))
            self.assertEqual(loader.wp(3).param1, 2)

            items[2]["params"][0] = 40
            with self.assertRaises(mavwp.MAVWPError):
                loader.load(self.write_plan(directory, items))

    def test_load_plan_complex_item(self):
        '''complex items such as surveys are not supported'''
        loader = mavwp.MAVWPLoader()
        survey = {"type": "ComplexItem", "complexItemType": "survey", "version": 5}
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(mavwp.MAVWPError, "survey"):
                loader.load(self.write_plan(directory, [survey]))
            with self.assertRaisesRegex(mavwp.MAVWPError, "invalid plan file"):
                loader.load(self.write_plan(directory, [{"type": "SimpleItem"}]))

    def assert_same_items(self, loader1, loader2):
        self.assertEqual(loader1.count(), loader2.count())
        for i in range(loader1.count()):
            w1 = loader1.wp(i)
            w2 = loader2.wp(i)
            for field in ['seq', 'frame', 'command', 'current', 'autocontinue',
                          'param1', 'param2', 'param3', 'param4', 'x', 'y', 'z']:
                v1 = getattr(w1, field)
                v2 = getattr(w2, field)
                if isinstance(v1, float) and math.isnan(v1):
                    self.assertTrue(math.isnan(v2), "item %u %s" % (i, field))
                else:
                    self.assertAlmostEqual(v1, v2, places=5, msg="item %u %s" % (i, field))

    def test_save_plan(self):
        '''a mission saved as a plan file loads back unchanged, and
        loads as it does from a QGC WPL file'''
        loader = mavwp.MAVWPLoader()
        loader.load(self.plan_filepath())
        with tempfile.TemporaryDirectory() as directory:
            plan_filename = os.path.join(directory, "saved.plan")
            loader.save_as_plan(plan_filename)
            with open(plan_filename) as f:
                plan = json.load(f)

            mission = plan["mission"]
            self.assertEqual(plan["fileType"], "Plan")
            self.assertEqual(mission["firmwareType"], mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
            self.assertEqual(mission["plannedHomePosition"], [-35.3632, 149.1652, 584])
            self.assertEqual(len(mission["items"]), 5)
            self.assertEqual([item["doJumpId"] for item in mission["items"]], [1, 2, 3, 4, 5])
            # NaN is written as null
            self.assertEqual(mission["items"][0]["params"],
                             [0, 0, 0, None, -35.3625, 149.1652, 30])

            reloaded = mavwp.MAVWPLoader()
            reloaded.load(plan_filename)
            self.assert_same_items(loader, reloaded)

            wpl_filename = os.path.join(directory, "saved.waypoints")
            loader.save(wpl_filename)
            from_wpl = mavwp.MAVWPLoader()
            from_wpl.load(wpl_filename)
            self.assert_same_items(from_wpl, reloaded)

    def test_save_plan_mission_item_int(self):
        '''MISSION_ITEM_INT latitudes and longitudes are saved in degrees'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        loader = self.make_mission([(WP, -35.0, 149.0), (WP, -35.1, 149.2)])
        with tempfile.TemporaryDirectory() as directory:
            filename = os.path.join(directory, "saved.plan")
            loader.save_as_plan(filename, vehicle_type=mavutil.mavlink.MAV_TYPE_QUADROTOR)
            with open(filename) as f:
                mission = json.load(f)["mission"]
        self.assertEqual(mission["vehicleType"], mavutil.mavlink.MAV_TYPE_QUADROTOR)
        self.assertEqual(mission["plannedHomePosition"], [-35.0, 149.0, 100])
        self.assertEqual(mission["items"][0]["params"], [0, 0, 0, 0, -35.1, 149.2, 100])

    def test_save_plan_mission_item_int_scaling(self):
        '''only MISSION_ITEM_INT positions are scaled when saved as a plan:
        lat/lon by 1e-7, local x/y by 1e-4; DO_SET_ACTUATOR's actuator 5/6
        are scaled by 1e-7, as are the positions ArduPilot stores for
        commands the XML does not mark hasLocation; other commands keep
        their values, and INT32_MAX ("not set") becomes null'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        loader = self.make_mission([(WP, -35.0, 149.0)])
        def add(frame, command, x, y):
            loader.add(mavutil.mavlink.MAVLink_mission_item_int_message(
                1, 1, loader.count(), frame, command,
                0, 1, 0, 0, 0, 0, x, y, 10))
        add(mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONTROL, 1, 0)
        add(mavutil.mavlink.MAV_FRAME_LOCAL_NED, WP, 12345, -20000)
        add(mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, WP,
            mavwp.INT32_MAX, mavwp.INT32_MAX)
        add(mavutil.mavlink.MAV_FRAME_MISSION, WP, 7, 8)
        # MAV_CMD_DO_SET_ACTUATOR, not in older definitions
        add(mavutil.mavlink.MAV_FRAME_MISSION, 187, 5000000, -2500000)
        add(mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_GUIDED_ENABLE, 390000000, 1040000000)
        with tempfile.TemporaryDirectory() as directory:
            filename = os.path.join(directory, "saved.plan")
            loader.save_as_plan(filename)
            with open(filename) as f:
                items = json.load(f)["mission"]["items"]
        self.assertEqual([item["params"][4:6] for item in items],
                         [[1, 0], [1.2345, -2.0], [None, None], [7, 8],
                          [0.5, -0.25], [39.0, 104.0]])

    def test_save_mission_item_int_scaling(self):
        '''MISSION_ITEM_INT x/y are saved in a QGC WPL file as they are
        in a plan: positions in degrees or metres, DO_SET_ACTUATOR's
        actuator 5/6 unscaled, other commands' values unchanged, and
        INT32_MAX ("not set") as NaN'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        loader = self.make_mission([(WP, -35.0, 149.0), (WP, -35.1, 149.2)])
        def add(frame, command, x, y):
            loader.add(mavutil.mavlink.MAVLink_mission_item_int_message(
                1, 1, loader.count(), frame, command,
                0, 1, 0, 0, 0, 0, x, y, 10))
        add(mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONTROL, 1, 0)
        add(mavutil.mavlink.MAV_FRAME_LOCAL_NED, WP, 12345, -20000)
        add(mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, WP,
            mavwp.INT32_MAX, mavwp.INT32_MAX)
        # MAV_CMD_DO_SET_ACTUATOR, not in older definitions
        add(mavutil.mavlink.MAV_FRAME_MISSION, 187, 5000000, -2500000)
        with tempfile.TemporaryDirectory() as directory:
            filename = os.path.join(directory, "saved.waypoints")
            loader.save(filename)
            with open(filename) as f:
                rows = [line.split('\t') for line in f.read().splitlines()[1:]]
        self.assertEqual([row[8:10] for row in rows],
                         [['-35.000000', '149.000000'],
                          ['-35.100000', '149.200000'],
                          ['1.000000', '0.000000'],
                          ['1.234500', '-2.000000'],
                          ['NaN', 'NaN'],
                          ['0.500000', '-0.250000']])

    def test_import_with_minimal_dialect(self):
        '''mavwp imports when the active dialect doesn't define the
        commands it scales'''
        env = dict(os.environ, MAVLINK_DIALECT="minimal")
        result = subprocess.run([sys.executable, "-c", "from pymavlink import mavwp"],
                                env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_load_plan_wrong_section_type(self):
        '''a plan whose mission, geoFence or rallyPoints is not an object
        is reported as an invalid plan file'''
        loaders = {"mission": mavwp.MAVWPLoader,
                   "geoFence": mavwp.MissionItemProtocol_Fence,
                   "rallyPoints": mavwp.MissionItemProtocol_Rally}
        with tempfile.TemporaryDirectory() as directory:
            for section, loader_class in loaders.items():
                with open(self.plan_filepath()) as f:
                    plan = json.load(f)
                plan[section] = []
                filename = os.path.join(directory, "test.plan")
                with open(filename, "w") as f:
                    json.dump(plan, f)
                with self.assertRaisesRegex(mavwp.MAVWPError, "invalid plan file"):
                    loader_class().load(filename)

    def test_wp_is_loiter(self):
        '''test is_loiter method'''
        loader = mavwp.MAVWPLoader()

        wp = self.makewp(1)
        wp.command = mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS
        loader.add(wp)

        wp = self.makewp(2)
        wp.command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        loader.add(wp)

        wp = self.makewp(2)
        wp.command = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
        loader.add(wp)

        self.assertTrue(loader.wp_is_loiter(0))
        self.assertFalse(loader.wp_is_loiter(1))
        self.assertFalse(loader.wp_is_loiter(2))

        assert True

    def test_is_location_command(self):
        loader = mavwp.MAVWPLoader()
        self.assertFalse(loader.is_location_command(mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH))
        self.assertTrue(loader.is_location_command(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT))
        self.assertTrue(loader.is_location_command(mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS))

    def make_mission(self, items):
        '''returns a MAVWPLoader holding a mission item for each of
        items, a list of (command, lat, lon) tuples'''
        loader = mavwp.MAVWPLoader()
        for (seq, (command, lat, lon)) in enumerate(items):
            loader.add(mavutil.mavlink.MAVLink_mission_item_int_message(
                1, 1, seq,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                command,
                0, 1, 0, 0, 0, 0,
                int(lat * 1.0e7), int(lon * 1.0e7), 100,
            ))
        return loader

    def location_go_around(self):
        '''a context in which MAV_CMD_DO_GO_AROUND is a location command,
        as it is with message definitions which mark it hasLocation'''
        entry = mavutil.mavlink.enums['MAV_CMD'][mavutil.mavlink.MAV_CMD_DO_GO_AROUND]
        return mock.patch.object(entry, 'has_location', True)

    def test_go_around_starts_path(self):
        '''a DO_GO_AROUND with a position is the start of the abort
        sequence's path, and is never flown to'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        LAND = mavutil.mavlink.MAV_CMD_NAV_LAND
        GO_AROUND = mavutil.mavlink.MAV_CMD_DO_GO_AROUND
        with self.location_go_around():
            loader = self.make_mission([
                (WP, -35.0, 149.0),         # 0: home
                (WP, -35.1, 149.0),         # 1
                (LAND, -35.2, 149.0),       # 2
                (GO_AROUND, -35.15, 149.0), # 3: abort sequence starts here
                (WP, -35.15, 149.1),        # 4
                (WP, -35.05, 149.1),        # 5
            ])
            self.assertFalse(loader.is_location_wp(loader.wp(3)))
            self.assertEqual(loader.view_list(), [[0, 1, 2], [3, 4, 5]])
            polygons = loader.polygon_list()
            go_around = loader.wp(3)
            self.assertEqual(polygons[1][0], (go_around.x, go_around.y, (255, 0, 127)))

    def test_go_around_mid_path(self):
        '''the path does not fly to a DO_GO_AROUND between waypoints'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        GO_AROUND = mavutil.mavlink.MAV_CMD_DO_GO_AROUND
        with self.location_go_around():
            loader = self.make_mission([
                (WP, -35.0, 149.0),         # 0
                (WP, -35.1, 149.0),         # 1
                (GO_AROUND, -35.15, 149.0), # 2
                (WP, -35.2, 149.0),         # 3
            ])
            self.assertEqual(loader.view_list(), [[0, 1, 3], [2, 3]])

    @contextlib.contextmanager
    def command_markup(self, cmd, **attributes):
        '''a context in which the MAV_CMD entry for cmd has the given
        attributes; an attribute given as None is removed, as in
        Python generated by a pymavlink which did not know it'''
        entry = mavutil.mavlink.enums['MAV_CMD'][cmd]
        missing = object()
        saved = {name: vars(entry).get(name, missing) for name in attributes}
        try:
            for name, value in attributes.items():
                if value is None:
                    vars(entry).pop(name, None)
                else:
                    setattr(entry, name, value)
            yield
        finally:
            for name, value in saved.items():
                if value is missing:
                    vars(entry).pop(name, None)
                else:
                    setattr(entry, name, value)

    def roi_mission(self):
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        ROI = mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION
        return self.make_mission([
            (WP, -35.0, 149.0),     # 0
            (WP, -35.1, 149.0),     # 1
            (ROI, -35.15, 149.1),   # 2
            (WP, -35.2, 149.0),     # 3
        ])

    def test_is_destination_command(self):
        loader = mavwp.MAVWPLoader()
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        ROI = mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION
        RTL = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
        with self.command_markup(WP, has_location=True, is_destination=True), \
             self.command_markup(ROI, has_location=True, is_destination=False), \
             self.command_markup(RTL, has_location=False, is_destination=False):
            self.assertTrue(loader.is_destination_command(WP))
            self.assertFalse(loader.is_destination_command(ROI))
            self.assertFalse(loader.is_destination_command(RTL))

    def test_destination_without_location(self):
        '''older definitions mark some commands isDestination without
        hasLocation; with no location they are not destinations'''
        loader = mavwp.MAVWPLoader()
        CHANGE_ALT = mavutil.mavlink.MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT
        with self.command_markup(CHANGE_ALT, has_location=False, is_destination=True):
            self.assertFalse(loader.is_destination_command(CHANGE_ALT))

    def test_location_not_destination_not_flown_to(self):
        '''the path does not go to a location which is not a destination'''
        ROI = mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION
        with self.command_markup(ROI, has_location=True, is_destination=False):
            loader = self.roi_mission()
            self.assertFalse(loader.is_location_wp(loader.wp(2)))
            # the ROI is a point of its own, so it still gets a marker:
            self.assertEqual(loader.view_list(), [[0, 1, 3], [2]])

    def test_location_markers(self):
        '''locations which are not destinations are each drawn as a
        point of their own, off the path'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        LAND = mavutil.mavlink.MAV_CMD_NAV_LAND
        ROI = mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION
        HOME = mavutil.mavlink.MAV_CMD_DO_SET_HOME
        with self.command_markup(ROI, has_location=True, is_destination=False), \
             self.command_markup(HOME, has_location=True, is_destination=False):
            loader = self.make_mission([
                (WP, -35.0, 149.0),     # 0
                (WP, -35.1, 149.0),     # 1
                (ROI, -35.15, 149.1),   # 2
                (HOME, -35.05, 149.05), # 3
                (WP, -35.2, 149.0),     # 4
                (LAND, -35.25, 149.0),  # 5
                (ROI, -35.3, 149.1),    # 6: after the landing
                (ROI, 0, 0),            # 7: no position, not drawn
            ])
            self.assertEqual(loader.view_list(), [[0, 1, 4, 5], [2], [3], [6]])
            polygons = loader.polygon_list()
            roi = loader.wp(2)
            self.assertEqual(polygons[1], [(roi.x, roi.y)])

    def test_is_destination_unknown(self):
        '''with Python generated before is_destination, the path is
        drawn as it was before is_destination was used'''
        ROI = mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION
        with self.command_markup(ROI, has_location=True, is_destination=None):
            loader = self.roi_mission()
            self.assertEqual(loader.view_list(), [[0, 1, 2, 3]])
        for cmd in [mavutil.mavlink.MAV_CMD_DO_LAND_START,
                    mavutil.mavlink.MAV_CMD_DO_GO_AROUND]:
            with self.command_markup(cmd, has_location=True, is_destination=None):
                self.assertTrue(mavwp.MAVWPLoader().is_location_command(cmd))
                self.assertFalse(mavwp.MAVWPLoader().is_destination_command(cmd))

    def test_zero_position_start_item(self):
        '''a start item without a position is not drawn from 0,0'''
        WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        LAND = mavutil.mavlink.MAV_CMD_NAV_LAND
        for start in [mavutil.mavlink.MAV_CMD_DO_LAND_START,
                      mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START,
                      mavutil.mavlink.MAV_CMD_DO_GO_AROUND]:
            with self.location_go_around():
                loader = self.make_mission([
                    (WP, -35.0, 149.0),     # 0
                    (LAND, -35.1, 149.0),   # 1
                    (start, 0, 0),          # 2
                    (WP, -35.2, 149.0),     # 3
                    (LAND, -35.1, 149.0),   # 4
                ])
                self.assertEqual(loader.view_list(), [[0, 1], [3, 4]])

class RallyTest(unittest.TestCase):
    '''tests functions related to loading waypoints and transferring them
    via the mission-item-protocol'''
    def test_rally_load(self):
        '''test loading rally points from old RALLY style file'''
        loader = mavwp.MissionItemProtocol_Rally()
        self.assertEqual(loader.mav_mission_type(),
                         mavutil.mavlink.MAV_MISSION_TYPE_RALLY)
        self.assertTrue(loader.is_location_command(mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT))

        # test loading a QGC WPL 110 file:
        rally_filepath = importlib_files(__spec__.parent).joinpath("rally-110.txt")
        loader.load(rally_filepath)
        self.assertEqual(loader.count(), 2)
        self.assertEqual(loader.wp(0).command, mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT)

        # test loading tradition "RALLY" style format:
        rally_filepath = importlib_files(__spec__.parent).joinpath("rally.txt")
        loader.load(rally_filepath)
        self.assertEqual(loader.count(), 2)
        self.assertEqual(loader.wp(0).command, mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT)

    def test_rally_load_altitude(self):
        '''test the altitude from an old RALLY style file is kept in metres'''
        loader = mavwp.MissionItemProtocol_Rally()
        with tempfile.TemporaryDirectory() as tmpdir:
            rally_filepath = os.path.join(tmpdir, "rally.txt")
            with open(rally_filepath, "w") as f:
                f.write("RALLY 40.071553\t-105.229401\t100.000000\t40.000000\t0.000000\t0\n")
            loader.load(rally_filepath)
        self.assertEqual(loader.count(), 1)
        self.assertEqual(loader.wp(0).z, 100)

    def test_rally_save(self):
        '''rally points loaded from an old RALLY style file are saved
        in degrees, and load back unchanged'''
        loader = mavwp.MissionItemProtocol_Rally()
        with tempfile.TemporaryDirectory() as tmpdir:
            rally_filepath = os.path.join(tmpdir, "rally.txt")
            with open(rally_filepath, "w") as f:
                f.write("RALLY -35.3632621\t149.1652374\t100\t40\t0\t0\n")
            loader.load(rally_filepath)
            saved_filepath = os.path.join(tmpdir, "rally-saved.txt")
            loader.save(saved_filepath)
            with open(saved_filepath) as f:
                row = f.read().splitlines()[1].split('\t')
            self.assertEqual(row[8:11], ['-35.363262', '149.165237', '100.000000'])
            reloaded = mavwp.MissionItemProtocol_Rally()
            reloaded.load(saved_filepath)
        self.assertEqual(reloaded.count(), 1)
        self.assertEqual(reloaded.wp(0).command, mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT)
        self.assertAlmostEqual(reloaded.wp(0).x, -35.3632621, places=6)
        self.assertAlmostEqual(reloaded.wp(0).y, 149.1652374, places=6)
        self.assertEqual(reloaded.wp(0).z, 100)

    def test_rally_load_plan(self):
        '''test loading rally points from a QGroundControl .plan file'''
        loader = mavwp.MissionItemProtocol_Rally()
        loader.load(importlib_files(__spec__.parent).joinpath("mission.plan"))
        self.assertEqual(loader.count(), 2)
        for w in [loader.wp(0), loader.wp(1)]:
            self.assertEqual(w.command, mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT)
            self.assertEqual(w.mission_type, mavutil.mavlink.MAV_MISSION_TYPE_RALLY)
        self.assertEqual(loader.wp(0).frame, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)
        self.assertEqual((loader.wp(0).x, loader.wp(0).y, loader.wp(0).z), (-35.3620, 149.1660, 40))
        self.assertEqual(loader.wp(1).frame, mavutil.mavlink.MAV_FRAME_GLOBAL)
        self.assertEqual(loader.wp(1).z, 620)

    def test_rally_load_plan_version_2(self):
        '''version 2 rally points are [lat, lon, alt], relative to home'''
        plan = {"fileType": "Plan",
                "rallyPoints": {"points": [[-35.3620, 149.1660, 40]], "version": 2}}
        loader = mavwp.MissionItemProtocol_Rally()
        with tempfile.TemporaryDirectory() as tmpdir:
            filename = os.path.join(tmpdir, "rally.plan")
            with open(filename, "w") as f:
                json.dump(plan, f)
            loader.load(filename)
        self.assertEqual(loader.count(), 1)
        self.assertEqual(loader.wp(0).frame, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)
        self.assertEqual(loader.wp(0).z, 40)

class NonAsciiCommentsTest(unittest.TestCase):
    def test_load(self):
        """Test that comments in mission, fence and rally files are read as UTF-8"""
        mission = "QGC WPL 110\n# 測定\n0\t1\t0\t16\t0\t0\t0\t0\t-35.3\t149.1\t584\t1\n"
        fence = "# 測定\n-35.1 149.1\n-35.2 149.0\n-35.2 149.2\n-35.0 149.2\n-35.2 149.0\n"
        rally = "# 測定\nRALLY -35.1 149.1 100 40 0 0\n"
        for loader_class, content, count in (
                (mavwp.MAVWPLoader, mission, 1),
                (mavwp.MissionItemProtocol_Fence, fence, 4),
                (mavwp.MAVFenceLoader, fence, 5),
                (mavwp.MissionItemProtocol_Rally, rally, 1),
                (mavwp.MAVRallyLoader, rally, 1)):
            with self.subTest(loader=loader_class.__name__), tempfile.TemporaryDirectory() as directory:
                filename = os.path.join(directory, "points.txt")
                with open(filename, "wb") as f:
                    f.write(content.encode("utf-8"))
                loader = loader_class()
                loader.load(filename)
                get_count = getattr(loader, "count", None) or loader.rally_count
                self.assertEqual(get_count(), count)

                with open(filename, "wb") as f:
                    f.write(content.encode("cp932"))
                with self.assertRaises(UnicodeDecodeError):
                    loader_class().load(filename)

    def test_non_ascii_line_error_message(self):
        """Test that the error for a rejected fence or rally line can be printed"""
        for loader_class, line, error in (
                (mavwp.MissionItemProtocol_Fence, "1 2 測定\n", mavwp.MAVFenceError),
                (mavwp.MAVFenceLoader, "1 2 測定\n", mavwp.MAVFenceError),
                (mavwp.MissionItemProtocol_Rally, "RALLY 1 2 測定\n", mavwp.MAVRallyError),
                (mavwp.MAVRallyLoader, "RALLY 1 2 測定\n", mavwp.MAVRallyError)):
            with self.subTest(loader=loader_class.__name__), tempfile.TemporaryDirectory() as directory:
                filename = os.path.join(directory, "points.txt")
                with open(filename, "wb") as f:
                    f.write(line.encode("utf-8"))

                with self.assertRaises(error) as context:
                    loader_class().load(filename)
                str(context.exception).encode("cp1252")

class LegacyRallyTest(unittest.TestCase):
    def test_save_preserves_landing_heading(self):
        """Legacy rally files store headings in degrees, not centidegrees."""
        with tempfile.TemporaryDirectory() as tmpdir:
            filename = os.path.join(tmpdir, "rally.txt")
            for heading in (0, 29, 113, 125, 9000, 18000, 35999):
                with self.subTest(heading=heading):
                    loader = mavwp.MAVRallyLoader()
                    loader.create_and_append_rally_point(
                        400715530, -1052294010, 100, 40, heading, 0)
                    loader.save(filename)
                    with open(filename) as f:
                        self.assertEqual(float(f.read().split()[5]), heading / 100.0)
                    restored = mavwp.MAVRallyLoader()
                    restored.load(filename)
                    before = loader.rally_point(0)
                    after = restored.rally_point(0)
                    for field in ("lat", "lng", "alt", "break_alt", "land_dir", "flags"):
                        self.assertEqual(getattr(after, field), getattr(before, field))
                    # A loaded point must still fit its MAVLink wire representation.
                    after.pack(mavutil.mavlink.MAVLink(None))


class FenceTest(unittest.TestCase):
    def test_fence_load(self):
        '''test loading rally points from old RALLY style file'''
        loader = mavwp.MissionItemProtocol_Fence()
        self.assertEqual(loader.mav_mission_type(),
                         mavutil.mavlink.MAV_MISSION_TYPE_FENCE)
        self.assertTrue(loader.is_location_command(mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION))

        # test loading a QGC WPL 110 file:
        fence_filepath = importlib_files(__spec__.parent).joinpath("fence-110.txt")
        loader.load(fence_filepath)
        self.assertEqual(loader.count(), 10)
        self.assertEqual(loader.wp(3).command, mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION)

        # test loading tradition lat/lng-pair style format:
        fence_filepath = importlib_files(__spec__.parent).joinpath("fence.txt")
        loader.load(fence_filepath)
        # there are 6 lines in the file - one return point, four fence
        # points and a "fence closing point".  We don't store the
        # fence closing point.
        self.assertEqual(loader.count(), 5)
        self.assertEqual(loader.wp(0).command, mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT)
        self.assertEqual(loader.wp(3).command, mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION)

    def test_fence_save(self):
        '''fence points loaded from an old lat/lng-pair style file are
        saved in degrees, and load back unchanged'''
        fence_filepath = importlib_files(__spec__.parent).joinpath("fence.txt")
        with open(fence_filepath) as f:
            points = [tuple(float(v) for v in line.split()) for line in f]
        loader = mavwp.MissionItemProtocol_Fence()
        loader.load(fence_filepath)
        with tempfile.TemporaryDirectory() as tmpdir:
            saved_filepath = os.path.join(tmpdir, "fence-saved.txt")
            loader.save(saved_filepath)
            reloaded = mavwp.MissionItemProtocol_Fence()
            reloaded.load(saved_filepath)
        # the file's closing point is not stored
        self.assertEqual(reloaded.count(), len(points) - 1)
        for i in range(reloaded.count()):
            self.assertEqual(reloaded.wp(i).command, loader.wp(i).command)
            self.assertAlmostEqual(reloaded.wp(i).x, points[i][0], places=6)
            self.assertAlmostEqual(reloaded.wp(i).y, points[i][1], places=6)

    def test_fence_load_plan(self):
        '''test loading the geofence from a QGroundControl .plan file'''
        loader = mavwp.MissionItemProtocol_Fence()
        loader.load(importlib_files(__spec__.parent).joinpath("mission.plan"))
        self.assertEqual(loader.count(), 6)
        for i in range(4):
            vertex = loader.wp(i)
            self.assertEqual(vertex.command, mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION)
            self.assertEqual(vertex.frame, mavutil.mavlink.MAV_FRAME_GLOBAL)
            self.assertEqual(vertex.param1, 4)
            self.assertEqual(vertex.mission_type, mavutil.mavlink.MAV_MISSION_TYPE_FENCE)
        self.assertEqual((loader.wp(2).x, loader.wp(2).y), (-35.3650, 149.1680))
        circle = loader.wp(4)
        self.assertEqual(circle.command, mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION)
        self.assertEqual((circle.param1, circle.x, circle.y), (25, -35.3628, 149.1648))
        breach_return = loader.wp(5)
        self.assertEqual(breach_return.command, mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT)
        self.assertEqual(breach_return.frame, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)
        self.assertEqual((breach_return.x, breach_return.y, breach_return.z), (-35.3615, 149.1655, 30))

    def test_fence_load_plan_home_circle(self):
        '''a home-centred circle is centred on the vehicle's home'''
        plan = {"fileType": "Plan",
                "geoFence": {"circles": [{"circle": {"center": [-35.36, 149.16], "radius": 300},
                                          "homeCentered": True, "inclusion": True, "version": 2}],
                             "polygons": [], "version": 2}}
        loader = mavwp.MissionItemProtocol_Fence()
        with tempfile.TemporaryDirectory() as tmpdir:
            filename = os.path.join(tmpdir, "fence.plan")
            with open(filename, "w") as f:
                json.dump(plan, f)
            loader.load(filename)
        self.assertEqual(loader.count(), 1)
        circle = loader.wp(0)
        self.assertEqual(circle.command, mavutil.mavlink.MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION)
        self.assertEqual((circle.param1, circle.x, circle.y), (300, 0, 0))

if __name__ == '__main__':
    unittest.main()
