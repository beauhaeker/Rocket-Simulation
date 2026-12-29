import pandas as pd
import plotly.express as px
import webbrowser
import plotly.graph_objects as go



def plot_3d_from_csv_with_mods(csv_file, html_output, title='3D Scatter Plot'):
    """
    Reads a CSV without headers (x,y,z) and generates an interactive 3D plot
    with a cubic bounding box so all axes scale equally.
    """

    try:
        df = pd.read_csv(csv_file, header=None, names=['x', 'y', 'z'])

        if df.shape[1] < 3:
            raise ValueError("The CSV file must have at least 3 columns for X, Y, and Z.")

        # Compute axis limits
        xmin, xmax = df['x'].min(), df['x'].max()
        ymin, ymax = df['y'].min(), df['y'].max()
        zmin, zmax = df['z'].min(), df['z'].max()

        xspan = xmax - xmin
        yspan = ymax - ymin
        zspan = zmax - zmin

        # Largest span
        max_span = max(xspan, yspan, zspan)

        # Axis midpoints
        xmid = (xmin + xmax) / 2
        ymid = (ymin + ymax) / 2
        zmid = (zmin + zmax) / 2

        half = max_span / 2

        x_range = [xmid - half, xmid + half]
        y_range = [ymid - half, ymid + half]
        z_range = [zmid - half, zmid + half]

        fig = px.line_3d(df, x='x', y='y', z='z', title=title)

        fig.update_layout(
            template='plotly_dark',
            title=dict(
                font=dict(color='white'),
                x=0.5,
                xanchor='center'
            ),
            scene_camera=dict(
                up=dict(x=0, y=1, z=0),
                eye=dict(x=1.5, y=1.5, z=1.5)
            ),
            scene=dict(
                xaxis=dict(
                    title='X',
                    range=x_range,
                    title_font=dict(color='white'),
                    tickfont=dict(color='white')
                ),
                yaxis=dict(
                    title='Y',
                    range=y_range,
                    title_font=dict(color='white'),
                    tickfont=dict(color='white')
                ),
                zaxis=dict(
                    title='Z',
                    range=z_range,
                    title_font=dict(color='white'),
                    tickfont=dict(color='white')
                ),
                aspectmode='cube'   # keep the box shape
            ),
            paper_bgcolor='#1e1e1e',
            plot_bgcolor='#1e1e1e'
        )

        fig.update_traces(line=dict(width=2.0, color='#00ccff'))

        fig.write_html(html_output)
        print(f"Plot saved successfully to '{html_output}'.")

        webbrowser.open(html_output)
        print("Opening plot in web browser...")

    except FileNotFoundError:
        print(f"Error: The file '{csv_file}' was not found.")
    except Exception as e:
        print(f"An error occurred: {e}")

def plot2D(file_path, output_html, title, nameX='X data', nameY='Y data') :
    plotData = pd.read_csv(file_path, header=None, names=[nameX, nameY])
    
    fig = px.line(plotData, x=nameX, y=nameY, title=title)
    
    fig.update_layout(
        template='plotly_dark',
        title=dict(
            font=dict(color='white'),
            x=0.5,
            xanchor='center'
        ),
        xaxis=dict(title_font=dict(color='white'), tickfont=dict(color='white')),
        yaxis=dict(title_font=dict(color='white'), tickfont=dict(color='white')),
        paper_bgcolor='#1e1e1e',
        plot_bgcolor='#1e1e1e')
    
    fig.update_traces(line=dict(color='#00ccff', width=2.0))
    fig.write_html(output_html)
    webbrowser.open(output_html)

def plot_three_signals(csv_file, html_output="plot.html", title="Data vs Time", dataType='y data', name1='data1', name2='data2', name3='data3'):
    """
    Reads a CSV with format:
        time, data1, data2, data3
    (no headers)

    Produces an interactive Plotly plot and exports it to HTML.
    """

    # Read CSV
    df = pd.read_csv(csv_file, header=None)
    df.columns = ["time", name1, name2, name3]

    # Create plot
    fig = go.Figure()

    fig.add_trace(go.Scatter(
        x=df["time"],
        y=df[name1],
        mode="lines",
        name=name1
    ))

    fig.add_trace(go.Scatter(
        x=df["time"],
        y=df[name2],
        mode="lines",
        name=name2
    ))

    fig.add_trace(go.Scatter(
        x=df["time"],
        y=df[name3],
        mode="lines",
        name=name3
    ))

    fig.update_layout(
        title=title,
        xaxis_title="Time",
        yaxis_title=dataType,
        template="plotly_white"
    )

    # Export interactive HTML
    fig.write_html(html_output)
    webbrowser.open(html_output)

def plot_four_signals(csv_file, html_output="plot.html", title="Data vs Time",
                      dataType="Value", name1="data1", name2="data2",
                      name3="data3", name4="data4"):
    df = pd.read_csv(csv_file, header=None)
    df.columns = ["time", name1, name2, name3, name4]

    fig = go.Figure()

    fig.add_trace(go.Scatter(x=df["time"], y=df[name1], mode="lines", name=name1))
    fig.add_trace(go.Scatter(x=df["time"], y=df[name2], mode="lines", name=name2))
    fig.add_trace(go.Scatter(x=df["time"], y=df[name3], mode="lines", name=name3))
    fig.add_trace(go.Scatter(x=df["time"], y=df[name4], mode="lines", name=name4))

    fig.update_layout(
        title=title,
        xaxis_title="Time [s]",
        yaxis_title=dataType,
        template="plotly_white"
    )

    fig.write_html(html_output)
    webbrowser.open(html_output)

if __name__ == "__main__":
    
    #plot_3d_from_csv_with_mods("positions.csv", "trajectory_plot.html", title='ACR Simulated Trajectories')
    
    # 2-column CSVs ------------------------------------------------------------

    #plot2D("velocityMagnitudeOverTime.csv", "velocityMagnitudeOverTime.html", "Velocity Magnitude Over Time", nameX="Time [s]", nameY="Velocity [m/s]")
    
    #plot2D("accelerationMagnitudeOverTime.csv","accelerationMagnitudeOverTime.html","Acceleration Magnitude Over Time",nameX="Time [s]",nameY="Acceleration [m/s^2]")
    
    #plot2D("finDeflectionCommandsOverTime.csv","finDeflectionCommandsOverTime.html","Fin Deflection Command Over Time",nameX="Time [s]",nameY="Fin Deflection Command [rad]")
    
    #plot2D("ei.csv", "ei.html", "ei over time")
    
    # 4-column CSVs: time + 3 signals -----------------------------------------
    
    plot_three_signals("positionOverTime.csv", html_output="positionOverTime.html", title="Position Over Time",dataType="Position [m]",name1="x pos",name2="y pos",name3="z pos" )
    
    #plot_three_signals("velocityOverTime.csv",html_output="velocityOverTime.html",title="Velocity Over Time",dataType="Velocity [m/s]",name1="vx",name2="vy",name3="vz")
    
    #plot_three_signals("accelerationOverTime.csv",html_output="accelerationOverTime.html",title="Acceleration Over Time",dataType="Acceleration [m/s^2]",name1="ax",name2="ay",name3="az")
    
    #plot_three_signals( "headingsOverTime.csv",html_output="headingsOverTime.html",title="Headings Over Time", dataType="Heading [rad]", name1="heading_x", name2="heading_y", name3="heading_z")
    
    plot_three_signals("pitchYawRollOverTime.csv",html_output="pitchYawRollOverTime.html",title="Pitch, Yaw, Roll Over Time",dataType="Angle [rad]",name1="pitch",name2="yaw",name3="roll")
    
    #plot_three_signals( "angularVelocityOverTime.csv",html_output="angularVelocityOverTime.html",title="Angular Velocity Over Time",dataType="Angular Velocity [rad/s]",name1="omega_x",name2="omega_y",name3="omega_z" )
    
    #plot_three_signals("angularAccelerationOverTime.csv",html_output="angularAccelerationOverTime.html",title="Angular Acceleration Over Time",dataType="Angular Acceleration [rad/s^2]",name1="alpha_x",name2="alpha_y",name3="alpha_z")
    
    #plot_three_signals("servoxyzvalues.csv", html_output="servoxyz.html", title="servoxyz values", name1="servox", name2="servoy", name3="servoz")
    
    #plot_three_signals("comRates.csv", html_output="comrates.html", title="commanded rates", name1="x command", name2="y command", name3 = "z command")
    
    # MEKF data
    
    #plot_three_signals("mekfPositions.csv", html_output="mekfPosition.html", title="Position Over Time",dataType="Position [m]",name1="x pos",name2="y pos",name3="z pos" )
    
    #plot_three_signals("mekfVelocities.csv",html_output="mekfVelocities.html",title="Velocity Over Time",dataType="Velocity [m/s]",name1="vx",name2="vy",name3="vz")
    
    #plot_three_signals("mekfAccelerations.csv",html_output="mekfAccelerations.html",title="Acceleration Over Time",dataType="Acceleration [m/s^2]",name1="ax",name2="ay",name3="az")
    
    #plot_three_signals("mekfheadings.csv", html_output="mekf_headings.html", title="MEKF Headings")
    
    #plot_three_signals("mekfPitchYawRoll.csv",html_output="mekfPitchYawRoll.html",title="MEKF Pitch, Yaw, Roll Over Time",dataType="Angle [rad]",name1="pitch",name2="yaw",name3="roll")
    
    #plot_three_signals( "mekfAngularVelocity.csv",html_output="mekfAngularVelocity.html",title="MEKF Angular Velocity Over Time",dataType="Angular Velocity [rad/s]",name1="omega_x",name2="omega_y",name3="omega_z" )
    
    #plot_three_signals("pidcomponents.csv", "pidcomponents.html", title="pid components", name1="p", name2="i", name3="d")
    
    # 5-column CSVs: time + 4 signals -----------------------------------------
    
    #plot_four_signals("quaternionOverTime.csv",html_output="quaternionOverTime.html",title="Quaternion Over Time",dataType="Quaternion Component",name1="q0",name2="q1",name3="q2",name4="q3")
    
    plot_four_signals("fincommands.csv", html_output="fincommands.html", title="fin commands", dataType="angle", name1="fin1", name2="fin2", name3="fin3", name4="fin4")