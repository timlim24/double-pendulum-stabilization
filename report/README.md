# Звіт (IEEE, Overleaf)

```
report/
├── main.tex                  текст звіту (IEEEtran, conference)
├── figures/
│   ├── fig_hardware.pdf      схема заліза
│   ├── fig_architecture.pdf  одне C-ядро для прошивки і ПК
│   ├── fig_state_machine.pdf автомат станів
│   ├── fig_sysid.pdf         SysID: стенд vs модель (дані 15.11.2026)
│   ├── fig_swingup_plan.pdf  план підйому
│   ├── fig_sil_run.pdf       симуляція: підйом, баланс, поштовх
│   └── make_figures.py       генерує всі фігури і друкує числа для тексту
└── report_overleaf.zip       main.tex + figures/ одним архівом
```

## Як завантажити в Overleaf

New Project → **Upload Project** → вибрати `report_overleaf.zip`. Компілятор — pdfLaTeX
(за замовчуванням). `IEEEtran` в Overleaf уже є.

## Як оновити фігури (наприклад, після нового SysID)

```bash
./venv/bin/python report/figures/make_figures.py
```

Скрипт перемальовує всі PDF і друкує числа, які стоять у тексті та в таблиці SIL
(похибки SysID, час підйому для 9 варіантів тощо). Якщо числа змінились — оновіть їх
у `main.tex` і перепакуйте архів:

```bash
cd report && rm -f report_overleaf.zip && zip -r report_overleaf.zip main.tex figures/*.pdf
```

## Фото стенду

Фото у звіті поки немає. Щоб додати: покладіть `stand.jpg` у `figures/` і вставте в
`main.tex`, наприклад у розділ «Testbench Hardware»:

```latex
\begin{figure}[t]
\centering
\includegraphics[width=\columnwidth]{stand.jpg}
\caption{The testbench.}
\label{fig:photo}
\end{figure}
```
