"""Small working Raspberry Pi controller, also usable on Windows.

Run: python terminal_example.py /dev/ttyUSB0   (or COM8 on Windows)
Uses the normal ESP32 'robot' firmware. No bench/trial protocol is needed.
Only this file handles the terminal; teammates can import RobotClient instead.
Install requirements.txt first. Close the other Python UI/Serial Monitor.
"""
import argparse
import json

from quadralearn_client import RobotClient


HELP = """
prepare              Supported robot -> configured starting stance
status               Read state, readiness, problems and completion records
floor                Confirm YOU placed it on the floor after Prepare completed
motion 0.01 0        Forward m/s, yaw rad/s (+left); negatives are allowed
start                Start using the current motion request
motion 0.005 0.03    Change motion while walking (example)
zero                 Land and hold current footprint; Start stays active
stop                 Land, restore nominal footprint, clear Start permission
imu                  Robot-frame roll/pitch/yaw and gyro (radians, radians/s)
feedback             All mathematical joint angles (radians), quality and age
feet [FL|FR|RL|RR]    FK foot-ball centres in robot frame (metres); default: all
disable              Explicit Disable PWM; support the robot first
request MODULE COMMAND [JSON]   Generic request for current/future modules
quit                 Stop first if on floor; never automatically disable PWM

Example order: prepare -> status until STATE_WAITING_FOR_FLOOR -> place robot
on floor -> floor -> motion 0.01 0 -> start. Readiness is enforced by ESP32.
An accepted reply is not proof that movement has finished; inspect status.
Zero keeps Start active: another nonzero motion resumes without a new Start.
"""


def show(reply):
    """All methods return the same envelope; only the payload varies by module."""
    print(f"id={reply['id']}  accepted={reply['accepted']}  {reply['code']}")
    payload = reply.get('data', reply.get('status', reply.get('info', reply.get('details'))))
    if payload is not None:
        print(json.dumps(payload, indent=2, allow_nan=False))


def finish(robot):
    """Keep the connection alive until normal stopping finishes."""
    status_reply = robot.get_status()
    if not status_reply['accepted']:
        show(status_reply)
        return False
    status = status_reply['status']
    if status['floor_confirmed']:
        reply = robot.stop()
        show(reply)
        if not reply['accepted']:
            return False
        if reply['code'] != 'LOCO_ALREADY_STOPPED':
            print('Waiting for Stop to finish; heartbeat remains active...')
            robot.wait_for_completion('stop', reply['id'])
        return True
    if status['pwm_state'] != 'PWM_DISABLED':
        print('Support the robot, use disable, then quit. PWM is not disabled automatically.')
        return False
    return True


def command(robot, line):
    """Translate terminal words to the same calls used by a future Pi server."""
    parts = line.split(maxsplit=3)
    if not parts:
        return True
    name = parts[0].lower()
    simple = dict(prepare=robot.prepare, floor=robot.confirm_on_floor,
                  start=robot.start, stop=robot.stop, status=robot.get_status,
                  imu=robot.get_imu, feedback=robot.get_feedback, disable=robot.disable_pwm)
    if name == 'help' and len(parts) == 1:
        print(HELP)
    elif name == 'quit' and len(parts) == 1:
        return not finish(robot)
    elif name in simple and len(parts) == 1:
        show(simple[name]())
    elif name == 'motion' and len(parts) == 3:
        show(robot.set_motion(float(parts[1]), float(parts[2])))
    elif name == 'zero' and len(parts) == 1:
        show(robot.set_motion(0.0, 0.0))
    elif name == 'feet' and len(parts) <= 2:
        show(robot.get_foot_positions(parts[1].upper() if len(parts) == 2 else None))
    elif name == 'request' and len(parts) >= 3:
        #Same envelope for future modules; only module/command/params change.
        show(robot.request(parts[1], parts[2], json.loads(parts[3]) if len(parts) == 4 else {}))
    else:
        print('Unknown command or arguments. Type help.')
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='USB UART device, e.g. COM8 or /dev/ttyUSB0')
    parser.add_argument('--baud', type=int, default=115200)
    args = parser.parse_args()
    robot = RobotClient(args.port, args.baud)
    try:
        robot.connect()
        print('Connected. Heartbeats run while you type. Nothing started automatically.')
        print(HELP)
        while True:
            try:
                if not command(robot, input('robot> ').strip()):
                    break
            except KeyboardInterrupt:
                print('\nUse stop or quit. Connection is still being maintained.')
            except (ValueError, RuntimeError, TimeoutError) as error:
                print(error)
    except (ConnectionError, OSError, EOFError) as error:
        print(f'Connection ending: {error}')
        print('No automatic retries or PWM shutdown. ESP32 applies its link-loss hold policy.')
    finally:
        robot.close()


if __name__ == '__main__':
    main()
