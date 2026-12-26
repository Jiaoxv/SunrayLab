"""Bounded local exploration. No motion authorization in the absence of a measured header."""
from features import features,header
def next_view(path,current,budget):
    lines=features(path)
    line=header(lines)
    if not line or line['a'][1]>current+.15:return None
    end=min(budget,line['b'][1]-.38,current+1.65)
    if end-current<.26:return None
    ahead=[g['a'][1] for g in lines if g['axis']=='z' and
           g['b'][2]>line['a'][2]+.6 and current+.35<g['a'][1]<=end]
    return dict(y=max(ahead) if ahead else end,boundary=line['b'][1],
        height=min(3.15,max(2.3,line['a'][2]+.32)),reason='riser' if ahead else 'header')
