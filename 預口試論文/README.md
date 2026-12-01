# 預口試計畫書工作目錄

2026-12-01：第二章感測、狀態回授與分割模型，以及第四章的實際位姿來源與理想化條件已修正。[替換片段與核對方式](第二章與實驗條件_修正包/README_替換方式.md)。

2026-12-01：第四章已依最新手臂模型驗證、導航比較、操作策略比較與住宅整合結果重寫，含 15 表、11 圖。正文、圖表與場景使用中文名稱。[完整稿](overleaf/04_ExperimentalResults.tex)、[替換方式與數值核對](第四章_最新實驗重整版/README_替換方式.md)、[Overleaf 替換包](第四章_最新實驗重整版_Overleaf.zip)。第五章已依相同結果更新，[第五章完整稿](overleaf/05_Conclusions.tex)、[第五章替換包](第五章_結論重整版_Overleaf.zip)。

中英文摘要已同步為 v0.9，補入獨立手臂模型驗證、完整住宅策略與 Holistic 移植配置比較；第五章亦補充兩類配置的操作受限情形。

從中午第三章插圖開始的 Overleaf 手動修改，依 [完整修改清單](overleaf/Overleaf_從第三章插圖開始_修改清單.md) 逐項進行；[22 張第三章圖的複製格式](overleaf/第三章_現行22張圖_插入片段.tex) 已統一整理。

更新：2026-11-24。正文採用學姐 Tsai 的 XeLaTeX 格式，現行修改以 `overleaf/` 內分節 `.tex` 與唯一書目主檔為準。

目前住宅任務為：**開門通行 → 茶几圓柱移動中抓取 → 車尾收納盒 → 開抽屜取筆並收納 → 關抽屜 → 回程推門穿過再關門 → 回起點**。不同版本的完成情形與失敗仍依各趟紀錄分別報告。

| 內容 | 現行來源 |
|---|---|
| 中英文摘要 | [Markdown](00_摘要.md)、[中文 TeX](overleaf/abstract_zh.tex)、[英文 TeX](overleaf/abstract_en.tex) |
| 第一章 | [1.1–1.2](overleaf/第一章_前言與動機_含圖.tex)、[1.4](overleaf/第一章_本文架構.tex)、[1.3.5 比較表](overleaf/01_03_05_research_comparison.tex)；1.3.1–1.3.4 完整稿目前不在本資料夾 |
| 第二章 | [來源索引](02_研究系統介紹.md) |
| 第三章 | [現行精簡與一致性修訂稿](第三章_精簡重整版/03_ResearchMethodology.tex)、[替換方式與核對說明](第三章_精簡重整版/README_替換方式.md) |
| 第四章 | [2026-12-01 最新實驗重寫稿](overleaf/04_ExperimentalResults.tex)、[替換與核對說明](第四章_最新實驗重整版/README_替換方式.md)、[七筆引用文獻](overleaf/第四章_參考文獻_完整.bib) |
| 第五章 | [結論與未來工作](overleaf/05_Conclusions.tex)、[替換與核對說明](第五章_結論重整版/README_替換方式.md)，已對應新版第四章 |
| 章節規劃 | [章節架構](論文章節架構.md)、[LaTeX 骨架](overleaf/chapters_outline.tex) |
| 參考文獻 | [thesis_references.bib](overleaf/thesis_references.bib)、[使用方式](參考文獻.md) |
| 本次修訂與待驗證項 | [修訂說明](overleaf/20261124_內容修訂說明.md) |
| 摘要上傳包 | [thesis_abstract_overleaf.zip](thesis_abstract_overleaf.zip)；入口 main.tex，目前僅編譯摘要 |
| 本次正文修訂包 | [20261124_計畫書修訂稿.zip](20261124_計畫書修訂稿.zip)；供替換學姐專案中的片段 |

2026-11-27：第三章現行來源為 `第三章_精簡重整版/03_ResearchMethodology.tex`，由 1,336 行精簡後，現行為 1,130 行，並省略封包與逾時等實作敘述，保留六項成本展開，共 42 組編號公式、13 張圖及 7 節／27 小節。`overleaf/03_01` 至 `03_07` 及兩份合併稿為較早分節版本；`build_manuscript_materials.py` 只重建那些舊合併稿，不更新現行精簡稿。

關節展開與後段併線已有圓柱操作紀錄，是否完成整體任務仍依各趟紀錄判定。現行圓柱選位已提供可配置的伸展成本；各批次權重及其效果須依當次設定與結果說明，不能將目前程式設定回填為舊批次的啟用證據。

2026-11-26 的第四、第五章合併稿與同名 Markdown 均為較早版本；現行兩章以 `overleaf/04_ExperimentalResults.tex` 與 `overleaf/05_Conclusions.tex` 為準。舊 Markdown、分章書目及舊摘要預覽已留存 [歷史版本](歷史版本/)，先前整併的文字備份為 `歷史版本/20261124_整併前備份.zip`。

本次未新增模擬實驗；本機未取得 XeLaTeX/BibTeX 編譯器，更新後的完整排版請在 Overleaf 檢查。舊 PDF 預覽不代表本次修訂內容。

英文參考方法圖已加入正文：[圖檔與插入格式](英文參考圖與Overleaf格式.zip)、[來源與放置位置](overleaf/figsrc/reference_figures/SOURCES.md)。

第一至三章已補比較表、平台與資料集表、八張圖及演算法框：[新增位置與使用方式](overleaf/第一至三章_新增內容與插圖位置.md)、[新增圖表與 Overleaf 內容包](第一至三章_新增圖表與Overleaf內容.zip)。
