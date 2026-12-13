"""Only run after the controller stops. Recompute checks from saved states."""
import numpy as np
import mujoco as mj
from observe import wrap,yaw

def audit(m,rows,samples):
    d = mj.MjData(m)
    by_name = {}
    errors = []
    for row,q in zip(rows,samples):
        if 'offset_mm' not in row:
            continue
        d.qpos[:] = q
        mj.mj_forward(m,d)
        tool,ring,hub = [d.body(n) for n in ('tool','ring','wheel')]
        angle = wrap(yaw(hub.xmat.reshape(3,3))-yaw(ring.xmat.reshape(3,3)))
        offset = 1000*np.linalg.norm((tool.xpos-ring.xpos)[:2])
        depth = 1000*(ring.xpos[2]+.008-tool.xpos[2])
        errors.append([abs(row['offset_mm']-offset),abs(np.degrees(wrap(np.deg2rad(row['rel_deg'])-angle))),
                       abs(row['overlap_mm']-depth)])
        by_name[row['name']] = dict(offset_mm=offset,angle=angle,z=ring.xpos[2],overlap_mm=depth)
    if not errors:
        return {}
    result = dict(hover_offset_mm=by_name['hover']['offset_mm'],
                  max_errors=dict(zip(['offset_mm','angle_deg','overlap_mm'],np.max(errors,axis=0))))
    if 'aligned' in by_name:
        result['aligned_offset_mm'] = by_name['aligned']['offset_mm']
    if 'probe' in by_name:
        probe = by_name['probe']
        result['probe_deg'] = np.degrees(wrap(probe['angle']-by_name['inserted']['angle']))
        turns = [v for k,v in by_name.items() if k.startswith('turn_')]
        if turns:
            angles = np.unwrap([v['angle'] for v in [probe,*turns]])
            result['turns'] = (angles[-1]-angles[0])/(2*np.pi)
            result['advance_mm'] = 1000*(probe['z']-turns[-1]['z'])
    return result

def final_audit(station):
    """Use only after returning from the end-to-end policy. No commands issued."""
    from station import HUB, SEAT, ROTOR_T, TOOL_START, ENTRY, SIDE
    m,d = station.m,station.d
    snapshot = mj.MjData(m)
    poses = []
    for q in station.checkpoints:
        snapshot.qpos[:] = q
        mj.mj_forward(m,snapshot)
        poses.append({k:snapshot.body(k).xpos.copy() for k in ['tool','rotor','ring']})
    disc,R = station.pose('rotor')
    ring,_ = station.pose('ring')
    tool,_ = station.pose('tool')
    gaps = {}
    for arm in SIDE:
        a,b = (d.geom(arm+'_grip_'+h+'_pad1').xpos for h in ('left','right'))
        gaps[arm] = 1000*(np.linalg.norm(a-b)-.008)
    values = dict(disc_lift_mm=1000*poses[0]['rotor'][2],
                  seated_xy_mm=1000*np.linalg.norm((poses[1]['rotor']-HUB)[:2]),
                  ring_entry_height_error_mm=1000*abs(poses[2]['ring'][2]-ENTRY),
                  tool_held_height_mm=1000*poses[3]['tool'][2],
                  tool_home_mm=1000*np.linalg.norm(tool-TOOL_START),
                  ring_drift_mm=1000*abs(ring[2]-poses[5]['ring'][2]),
                  rotor_xy_mm=1000*np.linalg.norm((disc-HUB)[:2]),
                  seat_error_mm=1000*abs(disc[2]-SEAT-ROTOR_T/2),
                  gaps_mm=gaps, load_N=station.bearing_load(), thread=bool(station.thread))
    values['settled'] = bool(values['tool_home_mm']<22 and values['ring_drift_mm']<1
                             and values['rotor_xy_mm']<4.2 and values['seat_error_mm']<2
                             and R[2,2]>.99 and min(gaps.values())>70 and station.thread
                             and values['load_N']>.02)
    return values
