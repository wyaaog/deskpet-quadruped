// 嘉立创EDA专业版 · 运行脚本
// 作用：在当前 PCB 中创建 66×80 板框 + 4 个 Ø2.4 NPTH 安装孔
// 用法：打开 PCB1 → 高级 → 运行脚本 → 新建脚本 → 粘贴本文件 → 运行
// 运行后如果看不到板子：视图 → 适合画布（或 Ctrl+Shift+H）
(async () => {
  const MM = 39.37007874015748; // 1 mm = 39.3700787 mil，PCB API 坐标单位是 mil
  const L_BOARD = 11; // 板框层
  const L_MULTI = 12; // 多层（通孔焊盘）
  const toast = (msg) => {
    try { eda.sys_Message.showToastMessage(msg, 1, 4000); } catch (e) { console.log(msg); }
  };

  try {
    toast('开始：创建 66×80 板框');
    const W = 66 * MM;
    const H = 80 * MM;
    const x0 = -W / 2, y0 = -H / 2, x1 = W / 2, y1 = H / 2;

    // 1. 板框：四条边，首尾相接
    const edges = [
      [x0, y0, x1, y0],
      [x1, y0, x1, y1],
      [x1, y1, x0, y1],
      [x0, y1, x0, y0],
    ];
    let nLine = 0;
    for (const [ax, ay, bx, by] of edges) {
      const r = await eda.pcb_PrimitiveLine.create('', L_BOARD, ax, ay, bx, by, 4, true);
      if (r) nLine++;
    }

    // 2. 四个 Ø2.4 非金属化安装孔，坐标 (±30, ±37) mm
    toast(`板框 ${nLine}/4 条，开始放安装孔`);
    const d = 2.4 * MM;
    const holes = [
      [-30, 37],
      [30, 37],
      [-30, -37],
      [30, -37],
    ];
    let nHole = 0;
    for (const [hx, hy] of holes) {
      const r = await eda.pcb_PrimitivePad.create(
        L_MULTI, '', hx * MM, hy * MM, 0,
        ['ELLIPSE', d, d], '', ['ROUND', d, d],
        0, 0, 0, false, 0
      );
      if (r) nHole++;
    }

    toast(`完成：板框 ${nLine}/4 条，安装孔 ${nHole}/4 个。若看不到请按 Ctrl+Shift+H 适合画布`);
    console.log('done', { nLine, nHole });
  } catch (e) {
    toast('脚本出错：' + (e && e.message ? e.message : e), 2, 8000);
    console.error(e);
  }
})();
