# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "marimo==0.25.1",
#     "matplotlib==3.10.7",
# ]
# ///

import marimo

__generated_with = "0.25.1"
app = marimo.App(width="medium")


@app.cell
def _():
    import math

    import marimo as mo
    import matplotlib.pyplot as plt

    return math, mo, plt


@app.cell
def _(mo):
    mo.md(r"""
    # Microstrip calculator

    Enter dimensions in **mils** and frequencies in **GHz**, then select
    **Calculate**.

    ## Equations

    The quasi-static effective dielectric constant is

    $$
    \begin{aligned}
    \epsilon_e &= \frac{\epsilon_r+1}{2} \\
    &\quad + \frac{\epsilon_r-1}{2}
    \left(1+12\frac{h}{W}\right)^{-1/2}.
    \end{aligned}
    $$

    The characteristic impedance is

    $$
    Z_0 =
    \begin{cases}
    \dfrac{60}{\sqrt{\epsilon_e}}
    \ln\left(\dfrac{8h}{W}+\dfrac{W}{4h}\right),
    & W/h \le 1, \\[6pt]
    \dfrac{120\pi}{\sqrt{\epsilon_e}
    \left[W/h+1.393+0.667\ln(W/h+1.444)\right]},
    & W/h > 1.
    \end{cases}
    $$

    Pozar equations 3.201 through 3.204 are

    $$
    f_{T1} \simeq \frac{c}{2\pi h}
    \sqrt{\frac{2}{\epsilon_r-1}}\tan^{-1}(\epsilon_r),
    \qquad
    f_{T2} \simeq \frac{c}{4h\sqrt{\epsilon_r-1}},
    $$

    $$
    f_{T3} \simeq \frac{c}{\sqrt{\epsilon_r}(2W+h)},
    \qquad
    f_{T4} \simeq \frac{c}{2h\sqrt{\epsilon_r}}.
    $$
    """)
    return


@app.cell
def _(mo):
    input_form = (
        mo.md(
            """
            ### Shared inputs
            {minimum_width}
            {maximum_width}
            {resonance_width}
            {transition_ghz}

            ### Substrate 1
            {height_1}
            {er_1}

            ### Substrate 2
            {height_2}
            {er_2}
            """
        )
        .batch(
            minimum_width=mo.ui.number(
                value=6,
                step=1,
                label="Minimum linewidth (mil)",
            ),
            maximum_width=mo.ui.number(
                value=120,
                step=1,
                label="Maximum linewidth (mil)",
            ),
            resonance_width=mo.ui.number(
                value=120,
                step=1,
                label="Transverse-resonance linewidth (mil)",
            ),
            transition_ghz=mo.ui.number(
                value=55,
                step=1,
                label="Device transition frequency (GHz)",
            ),
            height_1=mo.ui.number(
                value=12,
                step=1,
                label="Substrate height (mil)",
            ),
            er_1=mo.ui.number(
                value=3.5,
                step=0.1,
                label="Relative permittivity εr (unitless)",
            ),
            height_2=mo.ui.number(
                value=50,
                step=1,
                label="Substrate height (mil)",
            ),
            er_2=mo.ui.number(
                value=10,
                step=0.1,
                label="Relative permittivity εr (unitless)",
            ),
        )
        .form(submit_button_label="Calculate")
    )
    input_form
    return (input_form,)


@app.cell
def _(math):
    C = 299_792_458.0
    MIL_TO_M = 25.4e-6

    def characteristic_impedance(width, height, dielectric_constant):
        ratio = width / height
        effective_er = (
            (dielectric_constant + 1) / 2
            + (dielectric_constant - 1) / 2
            / math.sqrt(1 + 12 / ratio)
        )
        if ratio <= 1:
            return 60 / math.sqrt(effective_er) * math.log(
                8 / ratio + ratio / 4
            )
        return 120 * math.pi / (
            math.sqrt(effective_er)
            * (ratio + 1.393 + 0.667 * math.log(ratio + 1.444))
        )

    def mode_frequencies(height_mil, dielectric_constant, width_mil):
        height = height_mil * MIL_TO_M
        width = width_mil * MIL_TO_M
        er = dielectric_constant
        f_t1 = (
            C
            / (2 * math.pi * height)
            * math.sqrt(2 / (er - 1))
            * math.atan(er)
        )
        f_t2 = C / (4 * height * math.sqrt(er - 1))
        f_t3 = C / (math.sqrt(er) * (2 * width + height))
        f_t4 = C / (2 * height * math.sqrt(er))
        return f_t1, f_t2, f_t3, f_t4

    return characteristic_impedance, mode_frequencies


@app.cell
def _(characteristic_impedance, input_form, math, mo, mode_frequencies, plt):
    mo.stop(
        input_form.value is None,
        mo.md("Enter the parameters, then select **Calculate**."),
    )
    parameters = input_form.value
    values = list(parameters.values())
    mo.stop(
        any(
            value is None
            or not math.isfinite(value)
            or value <= 0
            for value in values
        ),
        mo.md("All inputs must be finite and greater than zero.").callout(
            kind="danger"
        ),
    )
    mo.stop(
        parameters["maximum_width"] <= parameters["minimum_width"],
        mo.md("Maximum linewidth must exceed minimum linewidth.").callout(
            kind="danger"
        ),
    )
    mo.stop(
        parameters["er_1"] <= 1 or parameters["er_2"] <= 1,
        mo.md("Relative permittivity must be greater than 1.").callout(
            kind="danger"
        ),
    )

    widths = [
        parameters["minimum_width"]
        + index
        * (
            parameters["maximum_width"]
            - parameters["minimum_width"]
        )
        / 199
        for index in range(200)
    ]
    cases = [
        (parameters["height_1"], parameters["er_1"]),
        (parameters["height_2"], parameters["er_2"]),
    ]
    figure, axes = plt.subplots(
        1,
        2,
        figsize=(11, 4.5),
        sharey=True,
    )
    report = ["## Parasitic-mode frequencies"]

    for axis, (height, er) in zip(axes, cases):
        impedances = [
            characteristic_impedance(width, height, er)
            for width in widths
        ]
        axis.plot(widths, impedances)
        axis.set_title(f"h = {height:g} mil, $\\epsilon_r$ = {er:g}")
        axis.set_xlabel("Linewidth (mil)")
        axis.set_ylabel("Characteristic impedance (ohm)")
        axis.grid(True)

        frequencies = mode_frequencies(
            height,
            er,
            parameters["resonance_width"],
        )
        report.extend(
            [
                "",
                f"### h = {height:g} mil, εr = {er:g}",
                "| Equation | Mode | Frequency | Assessment |",
                "|---|---|---:|---|",
            ]
        )
        for equation, name, frequency in zip(
            ("3.201", "3.202", "3.203", "3.204"),
            (
                "TM0 surface-wave threshold",
                "TE1 surface-wave cutoff",
                "Transverse resonance",
                "Parallel-plate mode",
            ),
            frequencies,
        ):
            frequency_ghz = frequency / 1e9
            assessment = (
                "Potential concern"
                if frequency_ghz <= parameters["transition_ghz"]
                else "Above device transition frequency"
            )
            report.append(
                f"| {equation} | {name} | {frequency_ghz:.2f} GHz | "
                f"{assessment} |"
            )

    figure.suptitle("Microstrip characteristic impedance")
    figure.tight_layout()
    mo.vstack([mo.md("\n".join(report)), figure])
    return


if __name__ == "__main__":
    app.run()
