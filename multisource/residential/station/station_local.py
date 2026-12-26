"""Local archive viewer with a small synthetic classifier. No command channel."""
import sys
from pathlib import Path
from fastapi import FastAPI
from fastapi.responses import FileResponse
import uvicorn
from defect_service import attach
def viewer(root):
    app=FastAPI(docs_url=None,redoc_url=None,openapi_url=None)
    attach(app)
    @app.get('/')
    def replay():return FileResponse(root/'Station.html')
    return app
if __name__=='__main__':
    d=Path(sys.argv[1])
    if not (d/'Station.html').exists():raise SystemExit('missing offline archive')
    uvicorn.run(viewer(d),host='127.0.0.1',port=8827)
