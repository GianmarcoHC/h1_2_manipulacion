% =========================================
% Clase del informe del reto R40-RT-H1_2-0002 (equipo Pastor-Humpiri).
% Formato de las guías de laboratorio de UTEC (portada, cabecera y pie, márgenes), como los informes de los retos de
% la capacitación, con recuadros para las preguntas de la sección 6 del enunciado y sus respuestas.
% =========================================
\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{informereto}[2026/12/12]
\DeclareOption*{\PassOptionsToClass{\CurrentOption}{article}}
\ProcessOptions\relax
\LoadClass[oneside, 12pt]{article}

\RequirePackage[utf8]{inputenc}
\RequirePackage[T1]{fontenc}
\RequirePackage{lmodern}
\RequirePackage{textcomp}
\RequirePackage[spanish,es-tabla,es-nodecimaldot,es-noshorthands]{babel}
\RequirePackage{geometry}
\RequirePackage{fancyhdr}
\RequirePackage{float}
\RequirePackage{graphicx, caption, subcaption}
\RequirePackage{amsmath, amssymb}
\RequirePackage{xcolor}
\RequirePackage[most]{tcolorbox}
\RequirePackage{hyperref}
\RequirePackage{listings}
\RequirePackage{setspace}
\RequirePackage{array}
\RequirePackage{booktabs}
\RequirePackage{tabularx}
\RequirePackage{longtable}
\RequirePackage[section,above]{placeins}
\RequirePackage{tikz}
\usetikzlibrary{arrows.meta, positioning, fit, calc}

\definecolor{CianUTEC}{HTML}{00E1FF}
\definecolor{GrisUTEC}{HTML}{4E4B4C}

% Caracteres que inputenc no trae de serie
\DeclareUnicodeCharacter{2212}{\ensuremath{-}}
\DeclareUnicodeCharacter{2264}{\ensuremath{\leq}}
\DeclareUnicodeCharacter{2265}{\ensuremath{\geq}}
\DeclareUnicodeCharacter{2248}{\ensuremath{\approx}}
\DeclareUnicodeCharacter{2192}{\ensuremath{\rightarrow}}
\DeclareUnicodeCharacter{00B1}{\ensuremath{\pm}}
\DeclareUnicodeCharacter{00D7}{\ensuremath{\times}}
\DeclareUnicodeCharacter{00B0}{\ensuremath{^\circ}}
\DeclareUnicodeCharacter{0394}{\ensuremath{\Delta}}
\DeclareUnicodeCharacter{03B1}{\ensuremath{\alpha}}
\DeclareUnicodeCharacter{03C8}{\ensuremath{\psi}}

% Datos del documento
\newcommand{\course}{Capacitación Unitree H1-2 -- Robotics 4.0 (R40-CAP-H1\_2-0001)}
\newcommand{\labnumber}{R40-RT-H1\_2-0002}
\newcommand{\labname}{Clasificación de objetos con brazos, manos y cámara}
\newcommand{\period}{diciembre de 2026}
\newcommand{\instructor}{Equipo Robotics 4.0}
\setcounter{tocdepth}{2}

% Código, rutas y nombres con guiones bajos
\DeclareRobustCommand{\cod}[1]{\texttt{\detokenize{#1}}}

% Página
\geometry{a4paper, left=27mm, right=27mm, top=28mm, bottom=28mm, heightrounded}
\pagestyle{fancy}
\fancyhf{}
\setlength{\headheight}{15pt}
\lhead{\textit{\small\course}}
\rfoot{-~\thepage~-}
\lfoot{\textit{\small reto~\labnumber}}
\renewcommand{\headrulewidth}{0.5pt}
\renewcommand{\footrulewidth}{0.5pt}
\setstretch{1.15}
\setlength{\emergencystretch}{3em}
\setlength{\parskip}{0.35em}
\captionsetup{justification=centering, font=small}
\hypersetup{colorlinks=true, linkcolor=black, urlcolor=blue!50!black, citecolor=black}
\addto\captionsspanish{\renewcommand{\contentsname}{Índice}}

% Portada
\newcommand{\makefrontpage}{%
  \thispagestyle{empty}
  \begin{center}
    \textbf{{\LARGE Universidad de Ingeniería y Tecnología}\\[0.5cm]
      {\Large Departamento de Ingeniería Mecatrónica}\\[1.5cm]}
    {\includegraphics[width=.4\textwidth]{imagenes/utec_logo.png}}\\[1.0cm]
    {\LARGE \textbf{\course}}\\[1cm]
    {\Large \textbf{Reto técnico \labnumber}}\\[1em]
    {\Large \labname}\\[1.0cm]
    {\Large \textbf{Instructor:}}\\[0.6em]
    {\Large \instructor}\\[1.2cm]
    {\Large \textbf{Estudiantes:}}\\[0.6em]
    {\Large Franco Pastor\\[.5em] Gianmarco Humpiri\\[1.0cm]}
    {\Large \textbf{UTEC}}\\[1.5em]
    {\LARGE \textbf{\period}}
  \end{center}
  \newpage
}

\renewcommand{\maketitle}{%
  \begin{center}
  \vspace*{0.5cm}
  {\huge \textbf{Reto técnico~\labnumber}}\\[0.8em]
  {\LARGE \textbf{\labname}}\\[0.8cm]
  \end{center}
}

% Pregunta del enunciado (sección 6 del PDF) y su respuesta corta (la cifra y cómo se obtuvo)
\newtcolorbox{Pregunta}[1]{enhanced, breakable, colback=GrisUTEC!6, colframe=GrisUTEC, boxrule=0.5pt, arc=1.5pt,
  left=6pt, right=6pt, top=4pt, bottom=4pt, before skip=8pt, after skip=4pt, fonttitle=\bfseries\small,
  coltitle=white, colbacktitle=GrisUTEC, title={Pregunta #1}}
\newtcolorbox{Respuesta}{enhanced, breakable, colback=CianUTEC!8, colframe=CianUTEC!70!black, boxrule=0.5pt,
  arc=1.5pt, left=6pt, right=6pt, top=3pt, bottom=3pt, before skip=4pt, after skip=8pt}

% Listados
\renewcommand{\lstlistingname}{C\'odigo}
\lstdefinestyle{bash}{language={}, basicstyle=\ttfamily\footnotesize, columns=fullflexible, keepspaces=true,
  frame=single, breaklines=true, backgroundcolor=\color{gray!10}, showstringspaces=false,
  literate={á}{{\'a}}1 {é}{{\'e}}1 {í}{{\'i}}1 {ó}{{\'o}}1 {ú}{{\'u}}1 {ñ}{{\~n}}1 {¿}{{?`}}1}
\lstset{style=bash}

% Esquemas
\tikzset{
  bloque/.style={draw=GrisUTEC, rounded corners=2pt, align=center, font=\footnotesize, inner sep=3pt,
    minimum height=0.9cm, text width=2.5cm},
  bloqueC/.style={bloque, fill=CianUTEC!30},
  bloqueG/.style={bloque, fill=GrisUTEC, text=white},
  bloqueL/.style={bloque, fill=GrisUTEC!10},
  flecha/.style={-{Stealth[length=5pt]}, semithick, GrisUTEC},
  rotulo/.style={font=\scriptsize, inner sep=1.5pt, text=GrisUTEC!80!black},
}
