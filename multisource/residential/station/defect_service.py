"""Local simulation lab, fixed-size RGB input. Never signs off component safety."""
from pathlib import Path
from fastapi import HTTPException,Request
from defect_model import predict,cv,np,names

def attach(app):
    path=Path(__file__).with_name('defect.xml')
    if not path.is_file():return
    model=cv.ml.RTrees_load(str(path))
    @app.post('/component')
    async def classify(request:Request):
        if request.headers.get('origin')!='http://'+request.headers.get('host',''):raise HTTPException(403)
        if request.headers.get('content-length')!='11520':raise HTTPException(400)
        payload=await request.body()
        if len(payload)!=11520:raise HTTPException(400)
        label=predict(model,np.frombuffer(payload,'u1').reshape(48,80,3))
        return dict(label=names[label],synthetic_training=True)
