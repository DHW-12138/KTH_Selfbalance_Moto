"""Pure-Python roll PID; reusable by the direct runner and ROS controller node.

Derivative is filtered measured roll rate. Conditional integration limits windup.
The gains are for connectivity testing, not a validated balance solution.
"""
import json
import math
from pathlib import Path


class RollPID:
    def __init__(self, config=None):
        self.config = dict(config or json.loads((Path(__file__).resolve().parent/'configs/roll_pid.json').read_text()))
        c=self.config
        keys=['kp_Nm_rad','ki_Nm_rad_s','kd_Nm_s_rad','target_roll_rad','output_sign',
              'torque_limit_Nm','integral_limit_rad_s','derivative_filter_hz']
        if not all(math.isfinite(c[k]) for k in keys):raise ValueError('PID parameters must be finite.')
        if min(c['kp_Nm_rad'],c['ki_Nm_rad_s'],c['kd_Nm_s_rad'])<0:raise ValueError('PID gains must be nonnegative.')
        if min(c['torque_limit_Nm'],c['integral_limit_rad_s'],c['derivative_filter_hz'])<=0 or c['output_sign'] not in [-1.,1.]:
            raise ValueError('Invalid PID limit, filter or output sign.')
        self.reset()

    def reset(self):
        self.integral=0.;self.rate=0.;self.last_time=None;self.last_output=0.;self.latest={}

    def update(self, obs):
        if getattr(obs,'input_mode','torque')!='torque':raise ValueError('Roll PID returns Nm; use torque input mode.')
        t=float(obs.time_s);angle=float(obs.roll_rad);rate=float(obs.roll_rate_rad_s)
        if not all(math.isfinite(v) for v in [t,angle,rate]):raise ValueError('PID observation must be finite.')
        if self.last_time is not None and t<self.last_time:self.reset()
        if self.last_time is not None and t==self.last_time:return self.last_output
        dt=0. if self.last_time is None else t-self.last_time
        c=self.config;error=c['target_roll_rad']-angle
        if self.last_time is None:self.rate=rate
        else:self.rate+=(1-math.exp(-2*math.pi*c['derivative_filter_hz']*dt))*(rate-self.rate)
        candidate=max(-c['integral_limit_rad_s'],min(c['integral_limit_rad_s'],self.integral+error*dt))
        p=c['kp_Nm_rad']*error;derivative=-c['kd_Nm_s_rad']*self.rate
        raw=p+c['ki_Nm_rad_s']*candidate+derivative
        # Accept integration while unsaturated, or when it reduces saturation.
        if abs(raw)<=c['torque_limit_Nm'] or raw*error<0:self.integral=candidate
        integral=c['ki_Nm_rad_s']*self.integral
        raw=c['output_sign']*(p+integral+derivative)
        output=max(-c['torque_limit_Nm'],min(c['torque_limit_Nm'],raw))
        self.latest={'error_rad':error,'p_Nm':c['output_sign']*p,'i_Nm':c['output_sign']*integral,
                     'd_Nm':c['output_sign']*derivative,'raw_Nm':raw,'output_Nm':output,
                     'saturated':abs(raw)>c['torque_limit_Nm']}
        self.last_time=t;self.last_output=output
        return output


_pid=RollPID()


def control(obs):
    return _pid.update(obs)


def reset():
    """Clear PID history when an interactive test is restarted."""
    _pid.reset()
