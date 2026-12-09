"""Run the integrated demonstration and open its recording in a browser."""
import argparse
import webbrowser
from adapter import RobotAdapter
from simulator import ROOT


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--no-open',action='store_true')
    parser.add_argument('--scene',type=int,choices=range(1,11),default=1,
                        help='choose one of the 10 complex traffic maps')
    parser.add_argument('--small',action='store_true',help='use the previous 30 by 17 maps')
    args=parser.parse_args()
    group='complex' if args.small else 'large'
    sim=RobotAdapter(ROOT/'scenarios'/group/f'{group}_{args.scene:02}.json')
    success=sim.run()
    out=sim.export_result(ROOT/'results'/'demo')
    replay=out/'trajectory'/'replay.html'
    print(replay)
    if not args.no_open:
        webbrowser.open(replay.resolve().as_uri())
    return 0 if success==(args.scene<=6) else 1


if __name__=='__main__':
    raise SystemExit(main())

