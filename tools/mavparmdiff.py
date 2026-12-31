#!/usr/bin/env python3
'''
compare two MAVLink parameter files
'''

from argparse import ArgumentParser
from contextlib import redirect_stdout
import fnmatch
import io
import json
import sys

from pymavlink import mavparm


def build_parser():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("file1", metavar="FILE1")
    parser.add_argument("file2", metavar="FILE2")
    parser.add_argument("-t",
                        help="use tabs delimiter between columns for the output",
                        default=False,
                        action='store_true',
                        dest='use_tabs')
    parser.add_argument("--full-diff",
                        help="include volatile and similar parameters",
                        default=True,
                        action='store_false',
                        dest='use_excludes')
    parser.add_argument("--hide-only1",
                        help="hide params only in first file",
                        default=False,
                        action='store_true')
    parser.add_argument("--hide-only2",
                        help="hide params only in second file",
                        default=False,
                        action='store_true')
    parser.add_argument("--param-docs",
                        help="show the meaning of parameter values (needs MAVProxy, and 'param download' to have been run)",
                        default=False,
                        action='store_true')
    parser.add_argument("--vehicle",
                        help="vehicle type for --param-docs (eg. Plane, Copter, Rover, Sub, Blimp, Heli, AntennaTracker)",
                        default=None)
    parser.add_argument("--param-xml",
                        help="apm.pdef.xml file to use for --param-docs instead of the downloaded one",
                        default=None)
    parser.add_argument("--json",
                        help="output parameter differences as JSON",
                        default=False,
                        action='store_true',
                        dest='json_output')
    parser.add_argument("--exit-code",
                        help="exit with status 1 if any differences are found",
                        default=False,
                        action='store_true')
    return parser


def get_value_info(args):
    '''return a callable(name, value) giving the meaning of a parameter value'''
    if args.vehicle is None and args.param_xml is None:
        print("--param-docs needs --vehicle or --param-xml")
        return None
    try:
        from MAVProxy.modules.lib.param_help import ParamHelp
    except ImportError as ex:
        print("--param-docs needs MAVProxy installed: %s" % ex)
        return None
    ph = ParamHelp()
    if args.param_xml is not None:
        ph.param_use_xml_filepath(args.param_xml)
    else:
        ph.vehicle_name = args.vehicle
    if ph.param_help_tree(True) is None:
        return None

    def value_info(name, value):
        info = ph.param_info(name, value)
        if info is None:
            return None
        return str(info)
    return value_info


def collect_diff(p1, p2, wildcard='*', show_only1=True, show_only2=True, value_info=None):
    '''collect parameter differences between p1 (FILE1) and p2 (FILE2)'''
    diffs = []
    keys = sorted(set(p1.keys()).union(set(p2.keys())))
    for k in keys:
        if not fnmatch.fnmatch(str(k).upper(), wildcard.upper()):
            continue
        in1 = k in p1
        in2 = k in p2
        if not in1:
            if show_only2:
                v2 = float(p2[k])
                entry = {"name": k, "status": "only_in_file2", "file1": None, "file2": v2}
                if value_info is not None:
                    entry["file2_info"] = value_info(k, v2)
                diffs.append(entry)
        elif not in2:
            if show_only1:
                v1 = float(p1[k])
                entry = {"name": k, "status": "only_in_file1", "file1": v1, "file2": None}
                if value_info is not None:
                    entry["file1_info"] = value_info(k, v1)
                diffs.append(entry)
        elif abs(p1[k] - p2[k]) > p2.mindelta:
            v1 = float(p1[k])
            v2 = float(p2[k])
            entry = {"name": k, "status": "changed", "file1": v1, "file2": v2}
            if value_info is not None:
                entry["file1_info"] = value_info(k, v1)
                entry["file2_info"] = value_info(k, v2)
            diffs.append(entry)
    return diffs


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    value_info = get_value_info(args) if args.param_docs else None

    p1 = mavparm.MAVParmDict()
    p2 = mavparm.MAVParmDict()
    if args.json_output:
        with redirect_stdout(io.StringIO()):
            p1.load(args.file1, use_excludes=args.use_excludes)
            p2.load(args.file2, use_excludes=args.use_excludes)
    else:
        p1.load(args.file1, use_excludes=args.use_excludes)
        p2.load(args.file2, use_excludes=args.use_excludes)

    diffs = collect_diff(
        p1,
        p2,
        show_only1=not args.hide_only1,
        show_only2=not args.hide_only2,
        value_info=value_info,
    )

    if args.json_output:
        print(json.dumps({
            "file1": args.file1,
            "file2": args.file2,
            "differences": diffs,
        }, indent=2))
    else:
        print("FILE1: %s" % args.file1)
        print("FILE2: %s" % args.file2)
        p2.diff(args.file1, use_excludes=args.use_excludes, use_tabs=args.use_tabs,
                show_only1=not args.hide_only1,
                show_only2=not args.hide_only2,
                header=True,
                value_info=value_info)

    if args.exit_code and diffs:
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
