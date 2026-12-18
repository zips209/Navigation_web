"""Workflow settings from the root of the current checkout or deployment."""
from pathlib import Path

import yaml


WORKFLOW = Path(__file__).resolve().parents[1] / "workflow.yaml"


def load_workflow():
    try:
        return yaml.safe_load(WORKFLOW.read_text())
    except yaml.YAMLError as exc:
        raise ValueError(f"workflow.yaml 格式错误：{exc}") from exc
