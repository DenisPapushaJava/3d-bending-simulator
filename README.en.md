# 3D Bending Simulator

[Русский](README.md) | **English**

A sheet metal bending simulator for manufacturing engineers. Use a STEP model to choose tooling and a bend sequence, check for collisions, and prepare reference drawings and DXF cutting contours.

**Alpha · Windows x64 portable.** Download the ZIP, extract it in full, and run `3d-bending-simulator.exe` from the package root. Install the Microsoft Visual C++ x64 Runtime if required. [Download](https://github.com/DenisPapushaJava/3d-bending-simulator/releases) · [Microsoft Visual C++ x64 Runtime](https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist)

## From part to cutting

1. **Part (Деталь).** Open a STEP file, choose the material, and check the thickness and recognized bends.
2. **Tooling (Инструмент).** Select a punch, die, and segments automatically or manually. The package includes a starter library of DXF tool profiles.
3. **Bending (Гибка).** Check the sequence in 3D. Letter labels identify the same bends on the part and in the step strip. Steps can be reordered manually and collisions are highlighted.
4. **Drawing / PDF and Flat pattern / DXF.** Prepare a reference drawing with views and sections, check the flat pattern dimensions, and save the cutting contours.

A [`.bend` project](docs/project-format.md) stores the source model, tooling, bend order, and drawing settings. Start with the [four-bend tray in 2 mm sheet](examples/tray-four-bends-2mm.step) or try the other [included STEP examples](examples/README.md).

[![Step-by-step tray simulation with bend labels and segmented tooling](docs/screenshots/04-bending.png)](docs/screenshots/04-bending.png)

## Drawings, cutting and 2D sketches

- **A4 and A3 PDF drawings.** Sheet metal drawings can include sections and a flat pattern. For supported tubes, drawings can include profile sizes, holes and slots, cut angles, and enlarged views of mitered ends. Long tubes can be shown with a break. [Part and tube drawings](docs/bending-drawing.md)
- **AutoCAD 2013 DXF.** Export in millimeters at 1:1, with measurements, rotation, and mirroring in the preview. Cutting contours use layer `0`. Lines and short bend marks use layer `BEND` by default. Edge notches and grouping into folders by thickness and material grade are also available. [Flat patterns and DXF](docs/flat-pattern.md)
- **Experimental features.** Build a part from a 2D profile and export it as STEP, or edit the bend radii of an imported part. [2D profile editor](docs/drawn-sheet-profile.md) · [Bend radius editing](docs/bend-radius-edit.md)

| Dimensioned flat pattern | Punch, die, and segments |
| :---: | :---: |
| [![Tray flat pattern with overall dimensions and a bend line offset](docs/screenshots/05-flat-pattern.png)](docs/screenshots/05-flat-pattern.png) | [![Punch, die opening, and segment selection](docs/screenshots/02-tools.png)](docs/screenshots/02-tools.png) |
| **Bend sections** | **DXF with short bend marks** |
| [![Tray sections with flange dimensions, angles, and radii](docs/screenshots/06b-drawing-sections.png)](docs/screenshots/06b-drawing-sections.png) | [![DXF preview with short marks and rotation and mirror controls](docs/screenshots/08-dxf-export.png)](docs/screenshots/08-dxf-export.png) |
| **2D profile editor** | **Tube drawing with a mitered end** |
| [![2D channel profile with dimensions, angles, and radii](docs/screenshots/09-sheet-profile.png)](docs/screenshots/09-sheet-profile.png) | [![Enlarged tube end view showing the cut angle and offset](docs/screenshots/10b-tube-detail.png)](docs/screenshots/10b-tube-detail.png) |

The [full gallery](docs/screenshots/README.md) also shows STEP import, the tool library, splitting a grouped bend, the demonstration press brake, and a collision example. Screenshots show the Russian interface.

## Check coverage

Geometric bend checks apply to supported constant-thickness sheet parts with straight bends. The press brake and backgauge are demonstration models. Some checks exclude cutouts. Part removal, transfer between setups, bending force, and springback are outside the calculation. Flat patterns are theoretical, and CNC program generation is currently unavailable. [Bend-check coverage](docs/bend-route.md)

## Development

C++20, Qt 6 Widgets, Open CASCADE, and CMake. Builds and tests run on Windows and Linux. Detailed documentation is in Russian. [Building and testing](docs/development.md) · [Architecture](docs/architecture.md) · [Changelog](CHANGELOG.md)

The project's own code is licensed under [MIT](LICENSE). Third-party licenses and notices are listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
