"""Real Chromium interaction tests; optional Playwright + Chromium required."""
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

pw = pytest.importorskip("playwright.sync_api")
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
import performance_dashboard as dashboard


def test_replay_camera_exports_and_view_roundtrip():
    browser_path = shutil.which("chromium") or shutil.which("chromium-browser")
    if not browser_path:
        pytest.skip("Chromium absent")
    # Snap Chromium cannot write arbitrary /tmp download paths.
    base = Path.home() / "snap/chromium/common"
    base.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="mpc-dashboard-ui-", dir=base) as root:
        root = Path(root)
        offsets = np.cumsum(np.resize([.04, .06, .07], 240))
        offsets[120:] += .8
        sample_seconds = 1700000000 + offsets - (.08 + .03 * np.sin(offsets * 4))
        measured_x = np.sin(offsets)
        measured_x[20:23] = np.nan
        frame = pd.DataFrame({
            "timestamp_seconds": 1700000000 + offsets,
            "measured_position_timestamp_sample_us": sample_seconds * 1e6,
            "tracking_reference_timestamp_seconds": sample_seconds,
            "first_reference_offset_seconds": np.full(len(offsets), .2),
            "measured_x": measured_x, "measured_y": np.cos(offsets),
            "measured_z": offsets / 5,
            "reference_x": np.sin(offsets) + .1, "reference_y": np.cos(offsets),
            "reference_z": offsets / 5,
            "reference_now_x": np.sin(offsets),
            "reference_now_y": np.cos(offsets),
            "reference_now_z": offsets / 5,
            "measured_vx_m_s": np.cos(offsets),
            "measured_vy_m_s": -np.sin(offsets),
            "measured_vz_m_s": np.full(len(offsets), .2),
            "reference_vx_m_s": np.cos(offsets) + .1,
            "reference_vy_m_s": -np.sin(offsets),
            "reference_vz_m_s": np.full(len(offsets), .2),
            "measured_ax_m_s2": -np.sin(offsets),
            "measured_ay_m_s2": -np.cos(offsets),
            "measured_az_m_s2": np.zeros(len(offsets)),
            "reference_ax_m_s2": -np.sin(offsets) + .1,
            "reference_ay_m_s2": -np.cos(offsets),
            "reference_az_m_s2": np.zeros(len(offsets)),
            "reference_alignment": ["source_sample"] * len(offsets),
            "external_mode_active": [0] * 5 + [1] * 235,
            "mode_known": [1] * 240,
            "solve_time_ms": [2.] * 240,
            "preview_reference_x": np.sin(offsets + .2),
            "preview_reference_y": np.cos(offsets + .2),
            "preview_reference_z": (offsets + .2) / 5,
        })
        path = root / "test.csv"
        frame.to_csv(path, index=False)
        path.with_name("test_manifest.json").write_text(json.dumps({
            "run_id": "ui_test", "environment": "sitl", "configured_solver_deadline_ms": 9
        }))
        (root / "solver_replay_latest.json").write_text(json.dumps({
            "format": "mpc-av-solver-replay-v1", "kind": "offline_deterministic_qp",
            "qp_samples": 2, "horizon": 30, "deadline_ms": 9,
            "generated_at_utc": "2026-10-03T00:00:00+00:00", "source_revision": "test",
            "source_dirty": False, "qp_sha256": "a" * 64,
            "replay_script_sha256": "b" * 64,
            "methodology": "Synthetic offline test QPs", "package_versions": {},
            "unavailable": [{"solver": "osqp", "reason": "not installed"}],
            "samples": [], "summaries": [{
                "solver": "hpipm", "scenario": "warm_hover", "samples": 2,
                "successes": 2, "timed_samples": 2, "solve_p50_ms": 1.2,
                "solve_p95_ms": 1.3, "solve_p99_ms": 1.4, "setup_p50_ms": None,
                "over_deadline": 0, "max_violation": 0,
                "max_abs_objective_gap": None, "max_first_input_gap": None,
            }],
        }))
        report, _ = dashboard.build_report(path, root, [path])
        with pw.sync_playwright() as p:
            browser = p.chromium.launch(executable_path=browser_path, headless=True,
                downloads_path=str(root), args=["--no-sandbox", "--use-gl=angle",
                "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
            page = browser.new_page(accept_downloads=True, viewport={"width":1500,"height":1100})
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(report.as_uri())
            page.wait_for_function("ready && !updating", timeout=30000)
            assert page.evaluate("byId('plot3d')._fullData[0].type") == "scatter3d"
            assert page.evaluate("!!byId('plot3d')._fullLayout.scene")
            assert page.evaluate("byId('plot3d').data[3].visible") == "legendonly"
            assert page.evaluate("getComputedStyle(document.body).backgroundColor") == "rgb(11, 17, 27)"
            for plot in ("position", "velocity", "acceleration"):
                assert page.evaluate("id=>byId(id).data.filter(trace=>trace.name===d.ref_label).length", plot) == 3
                assert page.evaluate("id=>byId(id).data.filter(trace=>trace.name===d.ref_label).every(trace=>trace.line.dash==='dash'&&trace.visible===true)", plot)
            assert page.evaluate("byId('position').data[0].customdata.some(Number.isFinite)")
            assert page.evaluate("sampleTimes.some((stamp,k)=>Math.abs(stamp-t[k])>.05)")
            assert page.evaluate("byId('position').data[0].x.filter(Number.isFinite).every((stamp,k)=>Math.abs(stamp-sampleTimes[k])<1e-6)")
            assert page.evaluate("byId('position').data[2].x.filter(Number.isFinite).every((stamp,k)=>Math.abs(stamp-t[k])<1e-6)")
            assert page.evaluate("byId('position').data[3].x.filter(Number.isFinite).every((stamp,k)=>Math.abs(stamp-d.preview_time[k])<1e-6)")
            assert page.evaluate("byId('error').data.every(trace=>trace.mode==='lines')")
            assert page.evaluate("byId('error').layout.yaxis4.range[0]") == 0
            assert page.evaluate("byId('comparison').data.length") == 2
            assert page.evaluate("JSON.stringify(byId('comparison').data[0].x)===JSON.stringify(byId('comparison').data[1].x)")
            assert page.evaluate("JSON.stringify(byId('comparison').data[0].y)===JSON.stringify(byId('comparison').data[1].y)")
            assert page.evaluate("byId('benchmarkPlot').data[0].name") == "HPIPM"
            assert page.evaluate("byId('benchmarkPlot')._fullData[0].type") == "scatter"
            assert page.evaluate("byId('benchmarkPlot').data[0].y[0]") == 1.2
            assert "2/2" in page.locator('#benchmarkTable').inner_text()
            assert "osqp: not installed" in page.locator('#benchmarkUnavailable').inner_text()

            def seek(k):
                page.evaluate("k=>{byId('seek').value=sampleTimes[k];byId('seek').dispatchEvent(new Event('input'));}", k)
                page.wait_for_function("!updating && renderedRevision===revision")

            seek(60)
            assert page.evaluate("byId('position').layout.shapes[0].x0===sampleTimes[index]")
            assert page.evaluate("byId('solver').layout.shapes[0].x0===sampleTimes[index]")
            assert page.evaluate("Math.abs(Number(byId('seek').value)-sampleTimes[index])<1e-6")
            before = page.evaluate("sampleTimes[index]")
            page.click("#stepForward")
            page.wait_for_function("!updating && renderedRevision===revision")
            assert abs(page.evaluate("sampleTimes[index]") - before - 1) < .08
            page.click("#stepBack")
            page.wait_for_function("!updating && renderedRevision===revision")
            assert abs(page.evaluate("sampleTimes[index]") - before) < .08
            page.click("#play"); page.wait_for_timeout(400); page.click("#pause")
            page.wait_for_function("!updating && renderedRevision===revision")
            stopped = page.evaluate("index")
            assert stopped > 60
            page.wait_for_timeout(250)
            assert page.evaluate("index") == stopped
            page.click("#reverse"); page.wait_for_timeout(400); page.click("#pause")
            page.wait_for_function("!updating && renderedRevision===revision")
            assert page.evaluate("index") < stopped
            page.select_option("#speed", "4")
            page.click("#play"); page.wait_for_timeout(400); page.click("#pause")
            assert page.evaluate("index") > stopped

            page.evaluate("for(let k=30;k<=90;k++){byId('seek').value=sampleTimes[k];byId('seek').dispatchEvent(new Event('input'));}")
            page.wait_for_function("!updating && renderedRevision===revision")
            assert page.evaluate("index") == 90
            assert page.evaluate("byId('plotXY').data[5].x[0]===d.px[90]")
            assert page.evaluate("byId('plotXY').data[0].x.length") == 91
            seek(50)
            assert page.evaluate("byId('plotXY').data[0].x.length") == 51
            seek(21)
            assert page.evaluate("byId('plotXY').data[5].x[0]") is None
            seek(125)
            assert page.evaluate("byId('plotXY').data[0].x.includes(null)")
            page.uncheck("#fullPath")
            assert page.evaluate("byId('plotXY').data[4].visible") is False

            xy = page.locator('#plotXY')
            xy.scroll_into_view_if_needed()
            initial_range = page.evaluate("byId('plotXY')._fullLayout.xaxis.range")
            page.locator('#plotXY .modebar-btn[data-title="Zoom in"]').click()
            assert page.evaluate("byId('plotXY')._fullLayout.xaxis.range") != initial_range
            page.locator('#plotXY .modebar-btn[data-title="Reset axes"]').click()
            page.locator('#plotXY .modebar-btn[data-title="Pan"]').click()
            box = xy.bounding_box()
            page.mouse.move(box['x']+200, box['y']+200)
            page.mouse.down();page.mouse.move(box['x']+260,box['y']+200,steps=5);page.mouse.up()
            assert page.evaluate("byId('plotXY')._fullLayout.xaxis.range") != initial_range
            page.locator('#plotXY .legendtoggle').first.click()
            page.wait_for_timeout(300)
            assert page.evaluate("byId('plotXY').data[0].visible") == "legendonly"
            page.locator('#plotXY .legendtoggle').first.click()
            camera_before = page.evaluate("byId('plot3d')._fullLayout.scene.camera")
            page.locator('#plot3d').scroll_into_view_if_needed()
            box = page.locator('#plot3d').bounding_box()
            page.mouse.move(box['x']+250,box['y']+250)
            page.mouse.down();page.mouse.move(box['x']+330,box['y']+280,steps=8);page.mouse.up()
            page.wait_for_timeout(300)
            assert page.evaluate("byId('plot3d')._fullLayout.scene.camera") != camera_before
            page.click('#resetCamera')
            page.wait_for_timeout(250)
            assert page.evaluate("byId('plot3d')._fullLayout.scene.camera.eye") == {'x':1.5,'y':1.5,'z':1.05}

            page.select_option('#phase','custom')
            page.fill('#phaseStart','1');page.fill('#phaseEnd','2');page.click('#applyPhase')
            page.wait_for_timeout(150)
            assert page.evaluate("phaseStart===1 && phaseEnd===2")
            for button in ['shotXY','shot3d','saveView']:
                with page.expect_download(timeout=15000) as info:page.click('#'+button)
                download = info.value
                assert download.failure() is None
                target = root / download.suggested_filename
                download.save_as(target)
                assert target.stat().st_size > (1000 if button!='saveView' else 100)
            saved = json.loads((root/'ui_test_view.json').read_text())
            assert saved['schema_version'] == 3
            seek(10)
            page.locator('#viewFile').set_input_files(str(root/'ui_test_view.json'))
            page.wait_for_function("!updating && renderedRevision===revision && index===125")
            assert page.evaluate("sampleTimes[index]") == saved['time_seconds']
            assert not page.locator('#fullPath').is_checked()
            page.screenshot(path=str(root/'dashboard.png'),full_page=True)
            assert errors == []
            browser.close()
