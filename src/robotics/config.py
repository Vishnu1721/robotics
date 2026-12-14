"""Project settings loaded from environment / .env.

Safety: this project is simulation-only. Validation rejects any configuration that could
reach a physical robot (non-sim mode or the real-robot DDS domain 0).
"""

from functools import lru_cache
from typing import Literal

from pydantic import Field, SecretStr, field_validator
from pydantic_settings import BaseSettings, SettingsConfigDict

REAL_ROBOT_DDS_DOMAIN = 0


class Settings(BaseSettings):
    model_config = SettingsConfigDict(env_file=".env", env_file_encoding="utf-8", extra="ignore")

    robot_mode: Literal["sim"] = "sim"
    unitree_domain_id: int = Field(default=1, ge=0, le=232)
    unitree_net_iface: str = "lo0"
    cyclonedds_home: str | None = None

    openai_api_key: SecretStr | None = None
    anthropic_api_key: SecretStr | None = None
    hf_token: SecretStr | None = None

    @field_validator("unitree_domain_id")
    @classmethod
    def _no_real_robot_domain(cls, v: int) -> int:
        if v == REAL_ROBOT_DDS_DOMAIN:
            raise ValueError("DDS domain 0 is used by real Unitree robots; simulation uses 1.")
        return v


@lru_cache
def get_settings() -> Settings:
    return Settings()
