from fastapi import FastAPI, UploadFile, File, Form, Header, HTTPException
from pydantic import BaseModel
from pathlib import Path
from typing import Optional, Dict
import hashlib
import json
import uuid

app = FastAPI()

UPLOAD_DIR = Path("uploads")
UPLOAD_DIR.mkdir(exist_ok=True)

API_KEY = "my-secret-key"


def check_auth(x_api_key: Optional[str]):
    if x_api_key != API_KEY:
        raise HTTPException(status_code=401, detail="Invalid API key")


class TextPayload(BaseModel):
    text: str
    source: Optional[str] = None
    meta: Optional[Dict] = None


@app.post("/api/text")
async def receive_text(
    payload: TextPayload,
    x_api_key: Optional[str] = Header(default=None)
):
    check_auth(x_api_key)

    text_id = str(uuid.uuid4())
    save_path = UPLOAD_DIR / "{}.json".format(text_id)

    save_path.write_text(
        json.dumps(payload.dict(), ensure_ascii=False, indent=2),
        encoding="utf-8"
    )

    return {
        "status": "ok",
        "type": "text",
        "id": text_id,
        "saved_to": str(save_path)
    }


@app.post("/api/upload")
async def receive_file(
    file: UploadFile = File(...),
    meta: str = Form("{}"),
    x_api_key: Optional[str] = Header(default=None)
):
    check_auth(x_api_key)

    file_id = str(uuid.uuid4())
    suffix = Path(file.filename).suffix
    save_path = UPLOAD_DIR / "{}{}".format(file_id, suffix)

    sha256 = hashlib.sha256()
    size = 0

    with open(save_path, "wb") as f:
        while True:
            chunk = await file.read(1024 * 1024)
            if not chunk:
                break
            f.write(chunk)
            sha256.update(chunk)
            size += len(chunk)

    try:
        meta_dict = json.loads(meta)
    except json.JSONDecodeError:
        meta_dict = {"raw_meta": meta}

    return {
        "status": "ok",
        "type": "file",
        "id": file_id,
        "original_filename": file.filename,
        "content_type": file.content_type,
        "size_bytes": size,
        "sha256": sha256.hexdigest(),
        "meta": meta_dict,
        "saved_to": str(save_path)
    }