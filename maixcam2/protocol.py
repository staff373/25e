def format_result(result, fps, latency_ms):  # 定义机器可解析日志格式，后续可直接改成 UART 输出。
    return "V,{},{},{},{},{},{},{},{:.2f},{:.1f},{},{},{},{},{:.1f},{},{:.2f},{:.2f},{:.2f},{},{},{},{:.1f},{:.2f},{}".format(  # 输出 CSV 风格的一行视觉结果。
        result["frame_id"],  # 输出帧号。
        result["valid"],  # 输出有效位。
        result["fresh"],  # 输出新鲜位。
        result["cx"],  # 输出中心 x。
        result["cy"],  # 输出中心 y。
        result["err_x"],  # 输出横向误差。
        result["err_y"],  # 输出纵向误差。
        result["confidence"],  # 输出置信度。
        fps,  # 输出估算帧率。
        latency_ms,  # 输出本帧延迟。
        result["state"],  # 输出跟踪状态。
        result["miss_count"],  # 输出连续丢失帧数。
        result["candidate_count"],  # 输出候选数量。
        result["score"],  # 输出候选评分。
        result["mode"],  # 输出拟合模式。
        result["border_black"],  # 输出黑框比例。
        result["inner_white"],  # 输出内部白色比例。
        result["side_black_min"],  # 输出四边最弱黑色比例。
        result["inner_valid"],  # 输出内框有效位。
        result["inner_cx"],  # 输出内框中心 x。
        result["inner_cy"],  # 输出内框中心 y。
        result["center_delta"],  # 输出内外中心偏差。
        result["thickness_imbalance"],  # 输出黑框厚度不均衡。
        result["smoothed"],  # 输出中心平滑标记。
    )  # 结束日志字符串格式化。
