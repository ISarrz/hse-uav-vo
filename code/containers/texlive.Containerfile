# Сборка отчёта: TeX Live medium + пакеты, которых в нём нет.
# podman build -t localhost/kurs-texlive -f code/containers/texlive.Containerfile .
FROM docker.io/texlive/texlive:latest-medium
RUN for p in csquotes threeparttable tablefootnote makecell chngcntr \
             tempora newtx biblatex-gost titlesec totcount \
             collection-langcyrillic biblatex biber cm-super \
             xifthen ifmtarg xstring; do \
        tlmgr install $p || exit 1; \
    done
