import yaml, os, argparse, pathlib
TEMPLATE = (pathlib.Path(__file__).parent/'templates'/'srdf_minimal.xml').read_text()
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', required=True, help='YAML with left/right joint_names, eef_link, base_link, disabled_collisions')
    ap.add_argument('--out', required=True, help='Output SRDF path')
    args = ap.parse_args()
    with open(os.path.expanduser(args.params),'r') as f:
        cfg = yaml.safe_load(f)
    jl = cfg['left']['joint_names']; jr = cfg['right']['joint_names']
    left = "\n".join([f'    <joint name="{j}"/>' for j in jl])
    right = "\n".join([f'    <joint name="{j}"/>' for j in jr])
    dis = cfg.get('disabled_collisions', [])
    dis_s = "\n".join([f'  <disable_collisions link1="{a}" link2="{b}" reason="Adjacent"/>' for a,b in dis])
    srdf = TEMPLATE.replace('<!-- JOINTS_LEFT -->', left).replace('<!-- JOINTS_RIGHT -->', right).replace('<!-- DISABLE_COLLS -->', dis_s)
    outp = pathlib.Path(os.path.expanduser(args.out)); outp.parent.mkdir(parents=True, exist_ok=True); outp.write_text(srdf)
if __name__ == '__main__':
    main()
