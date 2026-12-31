"""No transport, device or live acquisition. Only loaded by isolated profile."""
import time
from client.robots.base_robot import RobotBase
from adapters.openrail.body_robot import RobotBody as Tianji
from adapters.openrail.box600_isolated import sample, event, ROLES, TIMING


class RobotBody(Tianji):
    def __init__(self,config):
        RobotBase.__init__(self,config)
        self.state,self.rgb=sample()
        self.active=False
        self.count=0

    def retrieve_observation(self):
        time.sleep(.04)
        return {'obs.state':self.state.copy(),'ref_timestamp':time.monotonic_ns(),
                'readonly_evidence':{'timing':{k:{'reused':False,'virtual':True} for k in TIMING}},
                **{'cam.'+s:self.rgb[i] for i,s in enumerate(ROLES)}}

    def control_robot(self,action):
        if not self.active:
            self.active=True
            event('VIRTUAL_BEGIN')
        self.count+=1
        event('VIRTUAL_TARGET',index=self.count,action=str(action))

    def end_control(self):
        if self.active:
            self.active=False
            event('VIRTUAL_END',count=self.count)

    def close(self): self.end_control()
