# Building Intelligent Robots
### A Hands-On Guide to Robotics, ROS 2, and AI

A project-based, simulation-first book that teaches college students how to make
robots intelligent — from sensing and moving with purpose to decision-making,
learning, and reasoning with modern AI (LLMs/VLMs).

- **Author:** Jiya Nagpal
- **Audience:** Undergraduate engineering / CS students
- **Tooling:** [Quarto](https://quarto.org) → PDF, EPUB, and HTML
- **Code language:** Python (primary), C++ where ROS 2 favors it
- **Simulation:** Gazebo + RViz (all chapters), NVIDIA Isaac Sim (RL chapter)

## Repository structure

```
.
├── _quarto.yml            # Book configuration (parts, chapters, output formats)
├── index.qmd              # Preface
├── chapters/              # 17 chapters across 7 parts
├── appendices/            # Setup, refreshers, hardware, next steps
├── references.qmd         # Curated reading list
├── references.bib         # Bibliography
├── styles.css             # HTML styling
├── images/                # Figures and cover
└── code/                  # Companion code, organized per chapter
```

## Building the book

Install [Quarto](https://quarto.org/docs/get-started/), then from this directory:

```bash
quarto preview        # live HTML preview while writing
quarto render         # build all formats into _output/
quarto render --to pdf
quarto render --to html
quarto render --to epub
```

> PDF output requires a LaTeX distribution. The easiest route is:
> ```bash
> quarto install tinytex
> ```

## Status

Draft. The full structure, learning objectives, projects, and exercises are in
place as a scaffold; chapter prose is being written.

## Companion code

See [`code/README.md`](code/README.md) for the per-chapter layout.
