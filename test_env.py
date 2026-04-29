import rclpy
from gigabot_rviz.gym_gigabot_env import GigabotEnv

def main():
    rclpy.init()
    env = GigabotEnv()
    print("Resetting environment...")
    obs, info = env.reset()
    print(f"Obs shape: {obs.shape}  min={obs.min():.3f}  max={obs.max():.3f}")

    print("Running 20 random steps...")
    for i in range(20):
        action = env.action_space.sample()
        obs, reward, terminated, truncated, info = env.step(action)
        
        # Get dist_to_goal from info, default to 0.0 if not present
        dist = info.get('dist_to_goal', 0.0)
        print(f"  step {i+1:2d}  action={action}  reward={reward:7.2f}  dist={dist:.2f}m  done={terminated}")
        
        if terminated or truncated:
            print("  Episode ended - resetting")
            env.reset()
            
    print("Environment test passed!")
    rclpy.shutdown()

if __name__ == '__main__':
    main()
