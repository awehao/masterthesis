# Overleaf 現行檔案與編輯方式

**2026-12-01 晚：以 Overleaf 線上版為準（線上提交 4f7a789）同步本機；其後線上提交 4e6e1d3（刪四張圖、分割示例改實驗模型、第四章任務過程圖）已推送；線上提交 f76e101（第一章研究貢獻四點條列）已推送；線上提交 07f4970（第四章成本表、第三章流程圖與 3.7.4）已推送；線上提交 0f10818（第三章小結精簡、門扇與抽屜合併俯視圖依實驗紀錄）已推送；線上提交 bfce251（軸符號 ⊗、展開距離規則、第四章小結範圍）已推送。** 線上檔名為 `00_abstract.tex`、`01_Introduction.tex`、`02_ExpermentalSystem.tex`、`03_ResearchMethodology.tex`、`04_ExperimentResults.tex`、`05_FutureWork.tex`、`thesis.bib`；本機分節稿依下表切分，同一章各檔依序相接與線上原檔逐字相同。同步前舊檔留存於 [歷史版本/Overleaf線上版同步前_20261201_191330](../歷史版本/Overleaf線上版同步前_20261201_191330)。

- 新增 `01_03_literature_review.tex`（1.3.1–1.3.4）與 `02_problem_definition.tex`（2.5），第一、二章現已完整。
- 未同步：`nthuvars.tex` 保留佔位（線上版含個人資料，不放入 repo）；`thesis_references.bib` 保留本機版，因其比線上 `thesis.bib` 多 Nav2、KLD-AMCL、Mask R-CNN 三筆 DOI 及 Du 等人較新的出版資訊。
- 上層 `00_摘要.md`、`01_緒論.md` 等 Markdown 為較早草稿，未依線上版更新。
- 第五章（線上 23eeffa）已改用阿拉伯數字並列出導航方法、補分割測試集 IoU 0.7642、未來工作補輪式里程與雷射雜訊；適用範圍未加「理想里程與無雜訊雷射」（作者決定）。

2026-12-01：第二章感測與回授、住宅分割模型及第四章實際位姿來源已修正，見 [替換片段與核對方式](../第二章與實驗條件_修正包/README_替換方式.md)。

2026-12-01：第四章改採最新手臂模型驗證、導航比較、操作策略比較與住宅整合結果，含 6 節、15 表、11 圖。正文與圖表統一使用中文名稱。[完整稿](04_ExperimentalResults.tex)、[替換及核對方式](../第四章_最新實驗重整版/README_替換方式.md)、[Overleaf 替換包](../第四章_最新實驗重整版_Overleaf.zip)。`04_01` 至 `04_06` 已同步，但不與完整稿同時載入。第五章已依本版第四章更新成果與未來工作，見 [第五章替換說明](../第五章_結論重整版/README_替換方式.md)。

中英文摘要已同步為 v0.9，補入獨立手臂模型驗證、完整住宅策略與 Holistic 移植配置比較；第五章亦補充兩類配置的操作受限情形。

2026-11-27：第三章請使用 [現行精簡與一致性修訂稿](../第三章_精簡重整版/03_ResearchMethodology.tex)，本次刪減 197 行，含六項成本展開、42 組編號公式、13 張 PNG 及 7 節／27 小節；[替換方式](../第三章_精簡重整版/README_替換方式.md)。以下 22 張圖與分節合併稿說明屬較早版本，不要整份與現行稿同時載入。

2026-11-25 圖面修訂：[第三章圖片與圖說更新包](../第三章_圖片字級與圖說修訂.zip)。
19 張自繪圖已放大文字並移除圖內底部長句，分圖意義移至 LaTeX 圖說。
以約 14.7 cm 寬排版時，主要文字約 11 pt；正文建議使用 `0.98\textwidth`。
逐圖替換格式見 [第三章_圖說更新.tex](第三章_圖說更新.tex)。

**從中午第三章插圖開始逐項修改，請先看 [完整修改清單](Overleaf_從第三章插圖開始_修改清單.md)。**
圖說、標籤與確切位置整理於 [第三章 22 張圖插入片段](第三章_現行22張圖_插入片段.tex)。

更新：2026-11-24。格式沿用使用者提供的 `Tsai_thesis.zip`，Compiler 選 XeLaTeX。`main.tex` 載入 `thesis.tex`，目前預設仍只編譯摘要。

| 檔案 | 用途 |
|---|---|
| `abstract_zh.tex`、`abstract_en.tex` | 現行中英文摘要（各一頁版，取自線上 `00_abstract.tex`） |
| `nthuvars.tex`、`nthuthesis.cls`、`preamble.tex` | 封面變數、學姐範本及字型／排版設定 |
| `第一章_前言與動機_含圖.tex`、`01_03_literature_review.tex`、`01_03_05_research_comparison.tex`、`第一章_本文架構.tex` | 第一章：含 chapter 與 1.1–1.2；1.3.1–1.3.4；1.3.5 比較表；1.4 |
| `02_platform_and_interfaces.tex` | 含 chapter 與 2.1–2.2；平台規格、座標配置、感測與回授、命令鏈 |
| `02_software_and_integration.tex` | 2.3–2.4；含 Smac 2D、AMCL + EKF、Mask R-CNN 資料與示例 |
| `02_problem_definition.tex` | 2.5；問題定義與基本假設 |
| `02_workflow_and_recording.tex` | 2.6–2.7；住宅任務、研究範圍與記錄方式 |
| `../第三章_精簡重整版/03_ResearchMethodology.tex` | 第三章現行來源，精簡文字並核對現行程式 |
| `03_01_kinematics.tex` 至 `03_07_execution_compensation.tex` | 較早第三章分節來源，現行稿不由這些檔案重建 |
| `第三章_3.1至3.4完整稿.tex`、`第三章_3.4至3.7完整稿.tex` | 較早自動整併稿；含重疊 3.4，不與現行稿同時載入 |
| `04_ExperimentalResults.tex` | 2026-12-01 第四章完整稿；模型驗證、導航、操作策略及住宅整合比較與限制 |
| `04_01` 至 `04_06` | 由完整稿同步的分節副本；`04_04` 保留舊檔名，內容為操作策略比較 |
| `figsrc/ch04/` | 最新第四章使用的 11 張圖，PNG 另附 PDF、SVG 圖源 |
| `05_Conclusions.tex` | 2026-12-01 第五章現行稿；成果與未來工作已對應新版第四章 |
| `第四章_參考文獻_完整.bib` | 第四章實際引用七筆，均已收錄於唯一書目主檔 |
| `chapters_outline.tex` | 標題骨架；不要與完整正文同時載入 |
| `thesis_references.bib` | 全論文唯一書目主檔 |
| `第三章_圖說更新.tex` | 舊版 22 張圖的 figure 替換段落；現行 13 張圖依精簡稿處理 |
| `第一至三章_新增內容與插圖位置.md` | 本次八張新增圖、四份表格與演算法框的使用位置及證據 |
| `algorithm_preamble.tex` | 演算法框導言設定；本地 preamble 已載入 |

在學姐專案上修改時，上傳所需分節及 `figsrc` 圖片，再替換對應內容。書目統一使用：

```latex
\bibliographystyle{IEEEtran}
\bibliography{thesis_references}
```

若原 `thesis.bib` 有學姐專案其他章節仍需要的條目，先將獨有條目併入主檔，再切換；不要重複定義相同引用鍵。引用顯示問號時，確認 `\cite{key}` 與主檔鍵名一致，再於 Overleaf 使用 Recompile from scratch。

`python3 預口試論文/overleaf/build_manuscript_materials.py` 只更新較早分節合併稿及目錄，不會更新現行 `第三章_精簡重整版/03_ResearchMethodology.tex`。

第一至五章正文已依線上版收齊（2026-12-01 晚）；本機 `thesis.tex` 仍只編譯摘要，整本請於 Overleaf 編譯。現行第三章僅引用精簡稿內的 PNG，舊 PDF 圖源不代表本次正文的用圖清單。

本次檢查範圍與證據見 [20261124_內容修訂說明.md](20261124_內容修訂說明.md)。舊分章書目及舊 Markdown 已留存上層歷史版本。本機無 XeLaTeX/BibTeX，本次未產生新版摘要或整份論文 PDF。

2026-11-26 的第五章為歷史版本；現行 `05_Conclusions.tex` 已依 2026-12-01 第四章結果同步，替換包為 `第五章_結論重整版_Overleaf.zip`。第四章分章書目供核對及合併使用，請依引用鍵去重；完整專案仍統一使用 `thesis_references.bib`。本次只在主檔新增 Holistic 文獻鍵，並保留既有條目。

另補四張英文參考方法圖：Nav2（2.4.1）、旋轉表示（3.1.1）、卡爾曼濾波（3.4.1）、Mask R-CNN（3.5.1）。[插入片段](英文參考圖_插入格式.tex)及[來源清單](figsrc/reference_figures/SOURCES.md)均已整理；分節稿已含圖，不重複貼入。

較早新增圖表及重製來源見 [第一至三章_新增內容與插圖位置.md](第一至三章_新增內容與插圖位置.md)。該版第三章為 22 張圖，現行精簡稿為 13 張；不要將舊「16 張」或「22 張」插圖包整份併入現行稿。遮罩例圖執行既有權重的離線推論，未啟動模擬或訓練。
