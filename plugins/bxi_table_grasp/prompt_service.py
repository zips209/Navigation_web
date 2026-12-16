"""Prompt selection for the 4090 table-grasp service."""

import json

import httpx


async def choose_prompt(client, config, spec, target, images):
    tasks = spec.get("task_options") or [spec["task"]]
    choices = "\n".join(f"{i}. {task}" for i, task in enumerate(tasks))
    prompt = (
        "三张图依次是机器人当前的头部、左腕、右腕画面。"
        f"目标范围为「{target}」。从候选指令中选出当前最容易抓稳并提起的物品和夹爪组合。"
        "先用头部图识别桌面上可见的候选物品、位置和周围障碍。"
        "再结合左腕和右腕图，分别判断两只夹爪接近各物品的路径、对准程度和夹指两侧的空间。"
        "按每条指令指定的物品和手比较抓取成功的可能性，优先选择路径无遮挡、夹指有空间闭合、容易对准的组合。"
        "条件相近时，选需要移动和调整姿态更少的组合。候选顺序不代表优先级。"
        "仅输出所选指令的编号。\n" + choices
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
