"""Prompt selection for the 4090 table-grasp service."""

import json

import httpx


async def choose_prompt(client, config, spec, target, images):
    tasks = spec.get("task_options") or [spec["task"]]
    choices = "\n".join(f"{i}. {task}" for i, task in enumerate(tasks))
    prompt = (
        "三张照片依次来自同一机器人的头部、左腕、右腕，是抓取前的现场。"
        f"目标是{target}。根据头部图识别桌面物品和位置，用腕部图核对物品与各夹爪的相对位置。"
        "从下列指令中选出与可见物品、指定目标和适合抓取的手最匹配的一条。"
        "若多条同样合适，优先选择排在前面的指令。只返回所选编号。\n" + choices
    )
    payload = {
        "model": config["qwen_model"], "stream": False, "think": False,
        "messages": [{"role": "user", "content": prompt, "images": [images[k] for k in ("head", "left", "right")]}],
        "format": {"type": "object", "properties": {"choice": {"type": "integer", "enum": list(range(len(tasks)))}},
                   "required": ["choice"], "additionalProperties": False},
        "options": {"temperature": 0},
    }
    response = await client.post(config["ollama_url"].rstrip("/") + "/api/chat",
                                 json=payload, timeout=config["qwen_timeout_s"])
    data = response.raise_for_status().json()
    choice = json.loads(data["message"]["content"])["choice"]
    if type(choice) is not int or choice not in range(len(tasks)):
        raise ValueError("千问选择的编号不在当前模型的提示词列表中")
    return {"task": tasks[choice], "choice": choice,
            "qwen_ms": round(data["total_duration"] / 1e6), "load_ms": round(data["load_duration"] / 1e6)}


def install_prompt_routes(app, service, config, authorize):
    from fastapi import Header, HTTPException
    from pydantic import BaseModel

    class PromptRequest(BaseModel):
        model_id: str
        target: str
        head: str
        left: str
        right: str

    @app.post("/api/v1/grasp-prompt/warmup")
    async def warmup(x_shared_key: str = Header(default="")):
        authorize(x_shared_key)
        # Empty messages load the vision model without generating a decision.
        response = await service.http.post(config["ollama_url"].rstrip("/") + "/api/chat",
                                           json={"model": config["qwen_model"], "messages": [], "stream": False},
                                           timeout=config["qwen_timeout_s"])
        response.raise_for_status()
        return {"ready": True}

    @app.post("/api/v1/grasp-prompt")
    async def select_prompt(body: PromptRequest, x_shared_key: str = Header(default="")):
        authorize(x_shared_key)
        spec = service.settings.model_specs[body.model_id]
        try:
            return await choose_prompt(service.http, config, spec, body.target, body.model_dump())
        except (httpx.HTTPError, ValueError, KeyError, TypeError) as exc:
            raise HTTPException(502, detail=f"千问选择提示词失败：{exc}") from exc
