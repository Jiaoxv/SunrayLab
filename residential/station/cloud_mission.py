"""Cloud-guided transfer mode for the three facade SITL benchmark."""
from cloud_nav import portal,axes,np
from chain_route import follow

def execute(go,inspect,corner,sweep,rotate,event,now):
    crossing={}
    def scan(side):
        if side=='west':
            go('west_start',0,0,2.8)
            end,hit=inspect(side,0,13.5,0,2.8,3.95)
            sweep(side,0,0,end-1.1)
            go('west_down',0,0,2.8)
        elif side=='north':
            start,lateral=crossing['west']['start']
            go('north_start',start,lateral,2.35)
            end,hit=inspect(side,start,22.8,-lateral,2.35,3.4)
        elif side=='east':
            lateral,start=crossing['north']['start']
            go('east_start',lateral,start,2.8)
            end,hit=inspect(side,-start,.65,-lateral,2.8,1.10)
            sweep(side,-lateral,1.35-start,end-1.25)
            # Descend clear of the canopy, back over the middle of the observed span.
            mid=(start-1.35+1.25-end)*.5
            go('descent_scan',lateral,mid,6.9,.5)
            go('east_down',lateral,mid,2.8)
            go('east_return',lateral,start,2.8)
        else:raise RuntimeError('unknown face')
        return end,hit

    def transfer(side,dest,end,hit):
        # Ascertain the elbow again from an independent closer observation.
        normal,along=axes(hit['yaw'])
        point=np.array(hit['point'][:2])
        edge=float(point@along)
        if side=='west':
            go('west_repeat',0,end-1.1,2.8)
            go('nw_low',0,end+.95,1.05,.39)
            begin=now()
            go('nw_search',0,edge-1.28,1.05,.48)
            label='nw'
        else:
            start=crossing['west']['start']
            go('north_repeat',end,start[1],1.9)
            begin=now()-5
            go('north_exit',edge-2.45,point[1]+.89,1.05)
            label='ne'
        observed=corner(label,begin)
        if abs(observed-edge)>.55:raise RuntimeError('elbow inconsistent')
        point+=along*.7*(observed-edge)
        # The low entry passes under the header. Move out for imaging after yaw.
        stand=(float(point@normal),.94) if side=='west' else (.89,2.83)
        turn=portal(point,hit['yaw'],hit['next_yaw'],stand)
        next_normal,next_along=axes(hit['next_yaw'])
        entry=point+next_along*(2.5 if side=='west' else 3.65)-next_normal*stand[1]
        start=point+next_along*(3.5 if side=='west' else 4.35)-next_normal*max(2.66,stand[1])
        crossing[side]=dict(turn=turn,entry=entry,start=start,yaw=hit['yaw'])
        event('portal',dict(side=side,edge=point.tolist(),turn=turn.tolist(),
                            entry=entry.tolist(),start=start.tolist()))
        go(label,*turn,1.05,.43)
        rotate(hit['next_yaw'])
        go(dest+'_entry',*entry,1.05,.43)

    def reverse(side):
        c=crossing[side]
        if side=='north':
            go('ne_low',*c['entry'],1.05)
            go('ne_back',*c['turn'],1.05,.48)
        else:
            if 'north' not in crossing:go('north_retrace',*c['entry'],1.05,.43)
            go('north_back',*c['turn'],1.05,.62)
        rotate(c['yaw'])
        if side=='west':go('west_back',*(c['turn']-axes(c['yaw'])[1]*4.75),1.05,.48)
    return follow(scan,transfer,reverse,event)
