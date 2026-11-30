import numpy as np
from gymnasium.utils.env_checker import check_env

from gym_env import MotorcycleEnv


# 检查阶段使用0.5秒短回合，避免等待过久。
env = MotorcycleEnv(speed=4.0, duration=0.5)

try:
    check_env(env, skip_render_check=True)
    print("Gymnasium接口检查通过")

    # 相同种子下，初始观测应可重复。
    first, _ = env.reset(seed=123)
    second, _ = env.reset(seed=123)
    np.testing.assert_allclose(
        first, second, rtol=0, atol=1e-8
    )
    print("初始状态重复性检查通过")

    env.action_space.seed(123)

    # 分别测试零动作和随机动作。
    for mode in ["zero", "random"]:
        obs, info = env.reset(seed=123)
        total_reward = 0.0

        while True:
            action = (
                np.zeros(1, dtype=np.float32)
                if mode == "zero"
                else env.action_space.sample()
            )

            obs, reward, terminated, truncated, info = (
                env.step(action)
            )

            assert np.isfinite(obs).all()
            assert np.isfinite(reward)
            total_reward += reward

            if terminated or truncated:
                print(
                    f"{mode}: "
                    f"time={info['time_s']:.3f}s, "
                    f"reason={info['termination_reason']}, "
                    f"reward={total_reward:.3f}"
                )
                break

finally:
    env.close()