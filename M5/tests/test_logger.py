"""Logger 烟雾测试 - 覆盖正常流程和所有报错路径."""
import os
import sys
import warnings
from pathlib import Path

# 让测试脚本从仓库根导入 M5 package
REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))

import numpy as np
from M5.logger import Logger, load_log


def test_normal_flow():
    """正常流程: 创建 → 多次 log → save → load → to_dataframe."""
    print("=== test_normal_flow ===")
    logger = Logger(dt=0.002, fields=['q', 'dq', 'tau', 'ee_pose', 'block_poses'])

    # 模拟 100 步仿真
    for i in range(100):
        t = i * 0.002
        q = np.random.randn(7)
        dq = np.random.randn(7)
        tau = np.random.randn(7)
        ee_pose = np.eye(4)
        ee_pose[:3, 3] = np.random.randn(3)
        block_poses = np.tile(np.eye(4), (3, 1, 1))  # (3, 4, 4)
        logger.log(t=t, q=q, dq=dq, tau=tau, ee_pose=ee_pose, block_poses=block_poses)

    assert len(logger) == 100, f"len = {len(logger)}"
    assert logger.fields == ['q', 'dq', 'tau', 'ee_pose', 'block_poses']
    assert logger.dt == 0.002

    # get_array
    q_arr = logger.get_array('q')
    assert q_arr.shape == (100, 7), f"q shape = {q_arr.shape}"
    ee_arr = logger.get_array('ee_pose')
    assert ee_arr.shape == (100, 4, 4), f"ee_pose shape = {ee_arr.shape}"
    block_arr = logger.get_array('block_poses')
    assert block_arr.shape == (100, 3, 4, 4), f"block_poses shape = {block_arr.shape}"
    t_arr = logger.get_array('t')
    assert t_arr.shape == (100,), f"t shape = {t_arr.shape}"
    print(f"  get_array OK: q{q_arr.shape}, ee_pose{ee_arr.shape}, block_poses{block_arr.shape}")

    # save + load
    save_path = "/tmp/test_log.npz"
    logger.save(save_path)
    assert Path(save_path).exists()
    print(f"  save OK ({Path(save_path).stat().st_size} bytes)")

    loaded = load_log(save_path)
    assert set(loaded.keys()) == {'t', 'dt', 'q', 'dq', 'tau', 'ee_pose', 'block_poses'}
    assert loaded['q'].shape == (100, 7)
    assert loaded['ee_pose'].shape == (100, 4, 4)
    assert loaded['block_poses'].shape == (100, 3, 4, 4)
    assert float(loaded['dt']) == 0.002
    np.testing.assert_array_equal(loaded['q'], q_arr)
    print(f"  load_log OK, 内容匹配")

    # to_dataframe (应该跳过 ee_pose 和 block_poses, 给 warning)
    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter("always")
        df = logger.to_dataframe()
        warn_msgs = [str(wi.message) for wi in w]
    assert len(df) == 100
    # 应该有 t + 7*q + 7*dq + 7*tau = 22 列
    expected_cols = ['t'] + [f'q_{i}' for i in range(7)] + [f'dq_{i}' for i in range(7)] + [f'tau_{i}' for i in range(7)]
    assert list(df.columns) == expected_cols, f"列: {list(df.columns)}"
    # 应该有 warning 提到 ee_pose 和 block_poses 被跳过
    assert any('ee_pose' in m and 'block_poses' in m for m in warn_msgs), f"warnings: {warn_msgs}"
    print(f"  to_dataframe OK, 列数 {len(df.columns)}, 跳过矩阵字段并给 warning")

    os.remove(save_path)
    print("  PASS\n")


def test_init_validation():
    """__init__ 参数校验."""
    print("=== test_init_validation ===")

    # 空 fields
    try:
        Logger(dt=0.002, fields=[])
        assert False, "应该报错"
    except ValueError as e:
        print(f"  空 fields → ValueError: {e}")

    # 't' 保留名
    try:
        Logger(dt=0.002, fields=['q', 't'])
        assert False, "应该报错"
    except ValueError as e:
        print(f"  fields 含 't' → ValueError: {e}")

    # 'dt' 保留名
    try:
        Logger(dt=0.002, fields=['q', 'dt'])
        assert False, "应该报错"
    except ValueError as e:
        print(f"  fields 含 'dt' → ValueError: {e}")

    # 重复
    try:
        Logger(dt=0.002, fields=['q', 'q', 'dq'])
        assert False, "应该报错"
    except ValueError as e:
        print(f"  fields 重复 → ValueError: {e}")

    # 非字符串字段
    try:
        Logger(dt=0.002, fields=['q', 1])
        assert False, "应该报错"
    except ValueError as e:
        print(f"  fields 含非字符串 → ValueError: {e}")

    print("  PASS\n")


def test_log_field_mismatch():
    """log() 字段不匹配应报错."""
    print("=== test_log_field_mismatch ===")
    logger = Logger(dt=0.002, fields=['q', 'dq'])

    # 漏传
    try:
        logger.log(t=0.0, q=np.zeros(7))
        assert False, "应该报错"
    except ValueError as e:
        print(f"  漏传 dq → ValueError: {str(e)[:80]}...")

    # 多传 (手滑写 qq)
    try:
        logger.log(t=0.0, q=np.zeros(7), dq=np.zeros(7), qq=np.zeros(7))
        assert False, "应该报错"
    except ValueError as e:
        print(f"  多传 qq → ValueError: {str(e)[:80]}...")

    print("  PASS\n")


def test_shape_lock():
    """shape 锁定: 首次 log 后改 shape 应报错."""
    print("=== test_shape_lock ===")
    logger = Logger(dt=0.002, fields=['q'])
    logger.log(t=0.0, q=np.zeros(7))  # 锁定为 (7,)

    try:
        logger.log(t=0.002, q=np.zeros(8))  # 突然变 8
        assert False, "应该报错"
    except ValueError as e:
        print(f"  q 从 (7,) 变 (8,) → ValueError: {e}")

    print("  PASS\n")


def test_copy_safety():
    """log() 应该 copy 数据, 调用者后续修改原数组不影响已记录的."""
    print("=== test_copy_safety ===")
    logger = Logger(dt=0.002, fields=['q'])
    q = np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    logger.log(t=0.0, q=q)
    q[0] = 999.0  # 调用者修改原数组
    recorded = logger.get_array('q')
    assert recorded[0, 0] == 1.0, f"被污染: {recorded[0, 0]}"
    print(f"  原数组被修改后, 已记录的 q[0,0] 仍是 1.0 (不是 999) ✓")
    print("  PASS\n")


def test_empty_save():
    """没 log 过任何数据就 save, 应该 warn 但不报错."""
    print("=== test_empty_save ===")
    logger = Logger(dt=0.002, fields=['q'])
    save_path = "/tmp/test_empty.npz"

    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter("always")
        logger.save(save_path)
        warn_msgs = [str(wi.message) for wi in w]
    assert any('没记录' in m or '只有元数据' in m for m in warn_msgs), f"warnings: {warn_msgs}"
    print(f"  空 save → warning: {warn_msgs[0]}")

    loaded = load_log(save_path)
    assert loaded['t'].shape == (0,)
    assert float(loaded['dt']) == 0.002
    print(f"  空 save 后能 load, t shape = {loaded['t'].shape}")

    os.remove(save_path)
    print("  PASS\n")


def test_empty_to_dataframe_has_t_column():
    """没 log 过任何数据时 to_dataframe 仍应带 t 列."""
    print("=== test_empty_to_dataframe_has_t_column ===")
    logger = Logger(dt=0.002, fields=['q'])

    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter("always")
        df = logger.to_dataframe()
        warn_msgs = [str(wi.message) for wi in w]

    assert list(df.columns) == ['t'], f"列: {list(df.columns)}"
    assert df.shape == (0, 1), f"shape: {df.shape}"
    assert any('没记录' in m or '空 DataFrame' in m for m in warn_msgs), f"warnings: {warn_msgs}"
    print(f"  空 to_dataframe → columns={list(df.columns)}, shape={df.shape}")
    print("  PASS\n")


def test_save_creates_parent_dir():
    """save() 自动创建父目录."""
    print("=== test_save_creates_parent_dir ===")
    logger = Logger(dt=0.002, fields=['q'])
    logger.log(t=0.0, q=np.zeros(7))

    save_path = "/tmp/some_new_dir/sub/test.npz"
    if Path(save_path).parent.exists():
        import shutil
        shutil.rmtree("/tmp/some_new_dir")

    logger.save(save_path)
    assert Path(save_path).exists()
    print(f"  自动创建父目录 OK: {save_path}")

    import shutil
    shutil.rmtree("/tmp/some_new_dir")
    print("  PASS\n")


def test_load_missing_file():
    """load 不存在的文件应报 FileNotFoundError."""
    print("=== test_load_missing_file ===")
    try:
        load_log("/tmp/nonexistent_xyz.npz")
        assert False, "应该报错"
    except FileNotFoundError as e:
        print(f"  → FileNotFoundError: {e}")
    print("  PASS\n")


def test_scalar_field():
    """标量字段在 to_dataframe 里应该是 1 列."""
    print("=== test_scalar_field ===")
    logger = Logger(dt=0.002, fields=['energy'])
    for i in range(10):
        logger.log(t=i*0.002, energy=float(i))

    df = logger.to_dataframe()
    assert list(df.columns) == ['t', 'energy'], f"列: {list(df.columns)}"
    assert df['energy'].tolist() == list(range(10))
    print(f"  标量字段 'energy' → 1 列 ✓")
    print("  PASS\n")


def test_realistic_workload():
    """模拟真实任务: 30 秒 @ 500Hz = 15000 步, 看耗时和文件大小."""
    print("=== test_realistic_workload (15000 步) ===")
    import time

    logger = Logger(dt=0.002, fields=['q', 'dq', 'tau', 'ee_pose', 'block_poses'])

    start = time.time()
    for i in range(15000):
        logger.log(
            t=i*0.002,
            q=np.random.randn(7),
            dq=np.random.randn(7),
            tau=np.random.randn(7),
            ee_pose=np.eye(4),
            block_poses=np.tile(np.eye(4), (3, 1, 1)),
        )
    log_time = time.time() - start
    print(f"  15000 次 log() 耗时: {log_time*1000:.1f} ms ({log_time/15000*1e6:.1f} μs/step)")

    save_path = "/tmp/test_big.npz"
    start = time.time()
    logger.save(save_path)
    save_time = time.time() - start
    size_kb = Path(save_path).stat().st_size / 1024
    print(f"  save() 耗时: {save_time*1000:.1f} ms, 文件大小: {size_kb:.1f} KB")

    start = time.time()
    df = logger.to_dataframe()
    df_time = time.time() - start
    print(f"  to_dataframe() 耗时: {df_time*1000:.1f} ms, 行数: {len(df)}, 列数: {len(df.columns)}")

    os.remove(save_path)
    print("  PASS\n")


if __name__ == "__main__":
    test_normal_flow()
    test_init_validation()
    test_log_field_mismatch()
    test_shape_lock()
    test_copy_safety()
    test_empty_save()
    test_empty_to_dataframe_has_t_column()
    test_save_creates_parent_dir()
    test_load_missing_file()
    test_scalar_field()
    test_realistic_workload()
    print("=" * 50)
    print("全部 PASS ✓")
