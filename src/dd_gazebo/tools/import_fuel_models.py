#!/usr/bin/env python3
"""Gazebo Fuel 캐시(~/.gz/fuel)의 모델을 dd_gazebo/models 로 복사해 온다.

왜 복사하나:
  1) 인터넷 없이도 world가 뜨고 로딩이 빠르다.
  2) 옛 모델은 재질을 Gazebo Classic 방식(<script>)으로 적어 두어서
     새 Gazebo에서는 텍스처 없이 회색으로 나온다. PBR(<pbr>) 재질로 고쳐 쓴다.

사용법:
  gz fuel download -u "https://fuel.gazebosim.org/1.5/OpenRobotics/models/Oak tree"
  python3 import_fuel_models.py <dd_gazebo/models 경로>

모델 출처: Open Robotics (Gazebo Fuel), 각 모델 폴더의 model.config 참고.
"""
import glob
import os
import re
import shutil
import sys

CACHE = os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/openrobotics/models')
# 쓰지 않는 모델 (prius: 주행 플러그인이 달린 무거운 모델, cafe: 실내용, 나머지: 미사용)
SKIP = {'ground plane', 'sun', 'prius hybrid', 'cafe', 'office building', 'school',
        'radio tower', 'cardboard box', 'ambulance', 'telephone pole', 'speed limit sign'}


def pbr_block(tex_dir_uri, tex_dir):
    """textures 폴더에서 Diffuse/Normal 파일을 찾아 <pbr> 블록을 만든다."""
    files = os.listdir(tex_dir) if os.path.isdir(tex_dir) else []
    pick = lambda key: next((f for f in sorted(files)
                             if key in f.lower() and f.lower().endswith('.png')), None)
    albedo, normal = pick('diffuse'), None   # 옛 normal map은 형식이 달라 쓰지 않는다
    if not albedo:
        return None
    s = f'<albedo_map>{tex_dir_uri}/{albedo}</albedo_map>'
    if normal:
        s += f'<normal_map>{tex_dir_uri}/{normal}</normal_map>'
    return ('<diffuse>1 1 1 1</diffuse><specular>0.1 0.1 0.1 1</specular>'
            f'<pbr><metal>{s}<roughness>0.85</roughness><metalness>0.0</metalness></metal></pbr>')


def import_model(src_name, dst_root):
    versions = sorted(os.listdir(os.path.join(CACHE, src_name)), key=int)
    src = os.path.join(CACHE, src_name, versions[-1])
    name = src_name.replace(' ', '_')
    dst = os.path.join(dst_root, name)
    if os.path.exists(dst):
        shutil.rmtree(dst)
    shutil.copytree(src, dst, ignore=shutil.ignore_patterns('thumbnails', 'model-1_*.sdf', '*.orig'))

    sdf_path = os.path.join(dst, 'model.sdf')
    sdf = open(sdf_path, encoding='utf-8').read()

    # 1) Fuel 주소 -> 로컬 model:// 주소
    sdf = re.sub(r'https://fuel\.gazebosim\.org/1\.0/openrobotics/models/[^/]+/\d+/files/',
                 f'model://{name}/', sdf, flags=re.IGNORECASE)

    # 2) <pbr>가 없는 <script> 재질 -> PBR 재질
    how = 'mesh 자체 재질'
    if '<pbr>' in sdf:
        how = 'PBR (원본)'
        sdf = re.sub(r'<script>.*?</script>', '', sdf, flags=re.DOTALL)
    elif '<script>' in sdf:
        block = pbr_block(f'model://{name}/materials/textures',
                          os.path.join(dst, 'materials', 'textures'))
        if block:
            sdf = re.sub(r'<script>.*?</script>', block, sdf, flags=re.DOTALL)
            how = 'script -> PBR 변환'
    open(sdf_path, 'w', encoding='utf-8').write(sdf)
    return name, how


def scaled_copy(dst_root, name, new_name, scale, collision=True):
    """같은 모델을 크기만 키운 복사본 (include에는 scale 옵션이 없어서 따로 만든다)."""
    dst = os.path.join(dst_root, new_name)
    os.makedirs(dst, exist_ok=True)
    sdf = open(os.path.join(dst_root, name, 'model.sdf'), encoding='utf-8').read()
    sdf = sdf.replace('</uri>', f'</uri><scale>{scale} {scale} {scale}</scale>')
    if not collision:                      # 멀리 있는 배경용: 충돌 계산 생략
        sdf = re.sub(r'<collision.*?</collision>', '', sdf, flags=re.DOTALL)
    open(os.path.join(dst, 'model.sdf'), 'w', encoding='utf-8').write(sdf)
    cfg = open(os.path.join(dst_root, name, 'model.config'), encoding='utf-8').read()
    open(os.path.join(dst, 'model.config'), 'w', encoding='utf-8').write(cfg)


def main():
    dst_root = sys.argv[1]
    for src_name in sorted(os.listdir(CACHE)):
        if src_name in SKIP or not glob.glob(os.path.join(CACHE, src_name, '*', 'model.sdf')):
            continue
        name, how = import_model(src_name, dst_root)
        print(f'{name:22s} {how}')
    scaled_copy(dst_root, 'pine_tree', 'pine_tree_large', 2.6)
    scaled_copy(dst_root, 'pine_tree', 'pine_tree_mid', 1.7)
    scaled_copy(dst_root, 'pine_tree', 'pine_tree_far', 3.6, collision=False)
    scaled_copy(dst_root, 'fountain', 'fountain_large', 1.8)


if __name__ == '__main__':
    main()
