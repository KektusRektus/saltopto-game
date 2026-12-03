# Začni tady (pro Patrika)

Tohle je startovní balík repozitáře. Claude Code si přečte `CLAUDE.md` a dokumenty v `docs/` a ví, co a jak
dělat. Ty potřebuješ jednou nainstalovat nástroje.

## 1. Nainstaluj (Windows)
1. **Git** — správa verzí (každá změna je uložená a jde vrátit). https://git-scm.com → výchozí volby jsou OK.
2. **.NET SDK** (aktuální LTS) — překladač pro C#. https://dotnet.microsoft.com/download
3. **Godot 4, edice .NET** (ne ta obyčejná) — https://godotengine.org/download → „.NET“. Je to jen rozbalit.
4. **Node.js LTS** — jen kvůli referenční JS simulaci a golden datům. https://nodejs.org
5. **Claude Code** — podle návodu na https://docs.claude.com (hledej „Claude Code“). Běží v terminálu
   (PowerShell) ve složce projektu.
6. (Doporučeno) **GitHub účet** a **VS Code** jako editor na prohlížení kódu.

## 2. Založ projekt
1. Rozbal tenhle balík do složky, např. `C:\dev\saltopto-game`.
2. Otevři v ní PowerShell (v Průzkumníku: pravé tlačítko → Otevřít v terminálu).
3. Spusť `claude` a napiš třeba:
   > Přečti si CLAUDE.md a docs/. Začneme milníkem M0. Než cokoli uděláš, vysvětli mi plán.

Claude Code ti s gitem a GitHubem (vytvoření repozitáře, první commit) pomůže krok za krokem.

## 3. Jak s tím pracovat
- Jeden milník po druhém, malé kroky. Po každém kroku si nech říct, co máš vyzkoušet.
- Když něco nechápeš, ptej se: „vysvětli mi, co dělá tenhle soubor“. Je to normální a žádoucí.
- Testy (`dotnet test`) jsou tvoje pojistka proti špagetám: když projdou, fyzika se nerozbila.
- Rozhodnutí zapisuj do `docs/DECISIONS.md` (Claude to bude dělat sám).
- Licenční text GPLv3 přidá Claude v M0 (nebo ho vyber při zakládání repozitáře na GitHubu).
