"""RB Labs humanoid hackathon workspace (simulation-only)."""

__version__ = "0.1.0"


def main() -> None:
    from robotics.config import get_settings

    s = get_settings()
    print(f"robotics {__version__} | mode={s.robot_mode} | dds_domain={s.unitree_domain_id}")
