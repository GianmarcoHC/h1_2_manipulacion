% =========================================
% Clase del informe del reto R40-RT-H1_2-0002 (equipo Pastor-Humpiri).
% Mismo estilo que el informe del reto R40-RT-H1_2-0001 (seguidor de línea, github.com/fpastor-collab/
% h1_2_seguidor_linea): Pagella + Heros, acento azul, tablas booktabs con filas alternas, portada con el logo de UTEC.
% Añade los recuadros de pregunta y respuesta de la sección 6 del enunciado y los estilos de los esquemas.
% =========================================
\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{informereto}[2026/12/11]
\DeclareOption*{\PassOptionsToClass{\CurrentOption}{article}}
\ProcessOptions\relax
\LoadClass[11pt, a4paper]{article}

\RequirePackage[utf8]{inputenc}
\RequirePackage[T1]{fontenc}
\RequirePackage[spanish,es-noquoting,es-tabla,es-nodecimaldot,es-noshorthands]{babel}
\RequirePackage{tgpagella}
\RequirePackage{tgheros}
\RequirePackage{textcomp}
\RequirePackage[margin=2.3cm,top=2.6cm,bottom=2.4cm]{geometry}
\RequirePackage{fancyhdr}
\RequirePackage{titlesec}
\RequirePackage{float}
\RequirePackage{graphicx, caption, subcaption}
\RequirePackage{amsmath, amssymb}
\RequirePackage[table]{xcolor}
\RequirePackage[most]{tcolorbox}
\RequirePackage{listings}
\RequirePackage{array}
\RequirePackage{booktabs}
\RequirePackage{tabularx}
\RequirePackage{longtable}
\RequirePackage{enumitem}
\RequirePackage{needspace}
\RequirePackage[section,above]{placeins}
\RequirePackage{tikz}
\usetikzlibrary{arrows.meta, positioning, fit, calc}
\RequirePackage{pgfplots}
\pgfplotsset{compat=1.16}
\RequirePackage[hidelinks]{hyperref}

% ---------- colores (los del informe del seguidor) ----------
\definecolor{acento}{HTML}{1B64BE}
\definecolor{tinta}{HTML}{191919}
\definecolor{gris}{HTML}{666666}
\definecolor{fondo}{HTML}{F2F6FB}
\definecolor{fila}{HTML}{F5F5F5}
\definecolor{bien}{HTML}{008A17}
\definecolor{mal}{HTML}{C62828}
% nombres antiguos, que usan los esquemas
\colorlet{CianUTEC}{acento}
\colorlet{GrisUTEC}{gris}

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

% ---------- datos del documento ----------
\newcommand{\course}{Capacitación Unitree H1-2 -- Robotics 4.0}
\newcommand{\coursecode}{R40-CAP-H1\_2-0001}
\newcommand{\labnumber}{R40-RT-H1\_2-0002}
\newcommand{\labname}{Clasificación de objetos con brazos, manos y cámara}
\newcommand{\labshort}{Manipulación con el Unitree H1-2}
\newcommand{\period}{diciembre de 2026}
\newcommand{\instructor}{Equipo Robotics 4.0}
\setcounter{tocdepth}{2}

% ---------- texto ----------
\newcommand{\sans}{\fontfamily{qhv}\selectfont}
\titleformat{\section}{\sans\Large\bfseries\color{acento}}{\thesection}{0.8em}{}[\vspace{-0.4em}\color{acento}\rule{\linewidth}{0.8pt}]
\titleformat{\subsection}{\sans\large\bfseries\color{tinta}}{\thesubsection}{0.7em}{}
\titleformat{\subsubsection}{\sans\normalsize\bfseries\color{tinta}}{\thesubsubsection}{0.6em}{}
\titleformat{\paragraph}[runin]{\sans\normalsize\bfseries\color{tinta}}{}{0pt}{}
\titlespacing*{\section}{0pt}{1.4em}{0.9em}
\titlespacing*{\subsection}{0pt}{1.1em}{0.5em}
\captionsetup{font={small,sf},labelfont={bf,color=acento},labelsep=period}
\setlength{\parskip}{0.45em}
\setlength{\parindent}{0pt}
\setlength{\emergencystretch}{3em}
\setlist{itemsep=2pt,topsep=3pt}
\renewcommand{\arraystretch}{1.25}
\newcolumntype{Y}{>{\raggedright\arraybackslash}X}
\addto\captionsspanish{\renewcommand{\contentsname}{Índice}}

% Código, rutas y nombres con guiones bajos
% Código y rutas en monoespaciada; la línea puede cortarse tras '/' y '_' para que las rutas largas no se salgan.
\ExplSyntaxOn
\tl_new:N \l__reto_cod_tl
\DeclareRobustCommand{\cod}[1]{
  \tl_set:Nx \l__reto_cod_tl { \detokenize{#1} }
  \regex_replace_all:nnN { ([/\_]) } { \1 \c{allowbreak} } \l__reto_cod_tl
  \texttt{\small \l__reto_cod_tl}}
\ExplSyntaxOff
\newcommand{\si}{\textcolor{bien}{\textbf{Sí}}}
\newcommand{\no}{\textcolor{mal}{\textbf{No}}}
\newcommand{\cumple}{\textcolor{bien}{\textbf{cumple}}}
\newcommand{\pendiente}{\textcolor{mal}{\textbf{pendiente}}}

\newtcolorbox{destacado}[1][]{colback=fondo,colframe=acento,boxrule=0pt,leftrule=3pt,arc=0pt,
  left=8pt,right=8pt,top=6pt,bottom=6pt,fonttitle=\sans\bfseries,coltitle=acento,#1}

% ---------- cabecera y pie ----------
\pagestyle{fancy}
\fancyhf{}
\setlength{\headheight}{14pt}
\fancyhead[L]{\sans\footnotesize\color{gris} Reto \labnumber{} · \labshort}
\fancyhead[R]{\sans\footnotesize\color{gris} UTEC · \period}
\fancyfoot[C]{\sans\footnotesize\color{gris}\thepage}
\renewcommand{\headrulewidth}{0pt}
\renewcommand{\footrulewidth}{0pt}

% ---------- portada ----------
\newcommand{\makefrontpage}{%
  \begin{titlepage}
  \thispagestyle{empty}
  \centering
  \includegraphics[width=6.5cm]{imagenes/logo_utec_seguidor.png}\par
  \vspace{1.2cm}
  {\sans\large Departamento de Ingeniería Mecatrónica\par}
  \vspace{2.2cm}
  {\sans\large \course\par}
  {\sans\normalsize\color{gris} (\coursecode)\par}
  \vspace{1.6cm}
  {\color{acento}\rule{0.8\textwidth}{0.8pt}\par}
  \vspace{0.5cm}
  {\sans\large\bfseries\color{acento} Reto técnico \labnumber\par}
  \vspace{0.3cm}
  {\sans\fontsize{22}{27}\selectfont\bfseries\color{tinta} \labname\par}
  \vspace{0.5cm}
  {\color{acento}\rule{0.8\textwidth}{0.8pt}\par}
  \vspace{2.2cm}
  {\sans\normalsize\bfseries\color{gris} INSTRUCTOR\par}
  \vspace{0.15cm}
  {\large \instructor\par}
  \vspace{1.0cm}
  {\sans\normalsize\bfseries\color{gris} ESTUDIANTES\par}
  \vspace{0.15cm}
  {\large Gianmarco Humpiri \,{\normalsize\color{gris}(responsable de desarrollo)}\par}
  {\large Franco Pastor Alatrista \,{\normalsize\color{gris}(operador de seguridad)}\par}
  \vfill
  {\sans\large Lima, \period\par}
  \end{titlepage}
}
% El título ya está en la portada
\renewcommand{\maketitle}{}

% ---------- pregunta del enunciado (sección 6) y su respuesta corta ----------
\newtcolorbox{Pregunta}[1]{enhanced, breakable, colback=white, colframe=gris!60, boxrule=0.4pt, arc=0pt,
  left=8pt, right=8pt, top=4pt, bottom=4pt, before skip=10pt, after skip=3pt,
  fonttitle=\sans\bfseries\small, coltitle=gris, colbacktitle=white, attach title to upper={\ },
  title={Pregunta #1.}}
\newtcolorbox{Respuesta}{enhanced, breakable, colback=fondo, colframe=acento, boxrule=0pt, leftrule=3pt, arc=0pt,
  left=8pt, right=8pt, top=5pt, bottom=5pt, before skip=3pt, after skip=10pt}

% ---------- listados ----------
\renewcommand{\lstlistingname}{C\'odigo}
\lstdefinestyle{bash}{language={}, basicstyle=\ttfamily\footnotesize, columns=fullflexible, keepspaces=true,
  frame=none, breaklines=true, backgroundcolor=\color{fondo}, showstringspaces=false, xleftmargin=6pt,
  framexleftmargin=6pt,
  literate={á}{{\'a}}1 {é}{{\'e}}1 {í}{{\'i}}1 {ó}{{\'o}}1 {ú}{{\'u}}1 {ñ}{{\~n}}1 {¿}{{?`}}1}
\lstset{style=bash}

% ---------- esquemas ----------
\tikzset{
  bloque/.style={draw=acento, rounded corners=2pt, align=center, font=\sans\footnotesize, inner sep=3pt,
    minimum height=0.9cm, text width=2.5cm},
  bloqueC/.style={bloque, fill=acento!15},
  bloqueG/.style={bloque, fill=acento, text=white},
  bloqueL/.style={bloque, fill=fondo},
  flecha/.style={-{Stealth[length=5pt]}, semithick, gris},
  rotulo/.style={font=\sans\scriptsize, inner sep=1.5pt, text=gris},
}
