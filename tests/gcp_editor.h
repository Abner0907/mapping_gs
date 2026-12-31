#pragma once
// Built only for CTest. All clicks, draft persistence and optimization run
// in a scratch project. The input project is only ever used for reading.
namespace mg {
struct GroundEditorTest {
    static void waitFor(std::function<bool()> ready) {
        QElapsedTimer t;
        t.start();
        do {
            QApplication::processEvents(QEventLoop::AllEvents, 40);
            if (ready())
                return;
            QThread::msleep(10);
        } while (t.elapsed() < 20000);
        require(false, "等待原片超时");
    }
    static void key(QWidget *w, int k) {
        w->setFocus();
        for (auto type : {QEvent::KeyPress, QEvent::KeyRelease}) {
            QKeyEvent e(type, k, Qt::NoModifier);
            QApplication::sendEvent(w, &e);
        }
    }
    static void click(QWidget *w, QPointF at, QPointF pan = {}) {
        auto mouse = [&](QEvent::Type type, QPointF pos, Qt::MouseButton button, Qt::MouseButtons held) {
            QMouseEvent e(type, pos, w->mapToGlobal(pos), button, held, Qt::NoModifier);
            QApplication::sendEvent(w, &e);
        };
        mouse(QEvent::MouseButtonPress, at, Qt::LeftButton, Qt::LeftButton);
        if (!pan.isNull())
            mouse(QEvent::MouseMove, at + pan, Qt::NoButton, Qt::LeftButton);
        mouse(QEvent::MouseButtonRelease, at + pan, Qt::LeftButton, Qt::NoButton);
    }
    static void checkImport(QWidget *owner, QString dir, int epsg) {
        QFile f(path(dir, "controls.csv"));
        require(f.open(QIODevice::WriteOnly | QIODevice::NewOnly), "无法写入测试 CSV");
        f.write("name;X;Y;Z;role\nCG1;511000;3100000;92.5;control\nCP1;511100;3100100;93.5;check\n");
        f.close();
        QTimer::singleShot(80, owner, [] {
            auto dlg = qobject_cast<QDialog *>(QApplication::activeModalWidget());
            if (!dlg)
                return;
            auto preview = dlg->findChild<QTableWidget *>("gcpImportPreview");
            auto buttons = dlg->findChild<QDialogButtonBox *>();
            if (!preview || preview->rowCount() != 3 || !buttons ||
                !buttons->button(QDialogButtonBox::Ok)->isEnabled())
                dlg->reject();
            else
                buttons->button(QDialogButtonBox::Ok)->click();
        });
        auto imported = importControlFile(owner, f.fileName(), epsg, 0, false, {});
        require(imported.points.size() == 2 && imported.points[1].check &&
                    imported.points[0].xyz[2] == 92.5 && imported.epsg == epsg,
                "像控点预览或类型解析失败");
    }
    template <class Editor> static void runChecks(QString project, QString screenshot) {
        QTemporaryDir scratch;
        require(scratch.isValid(), "无法创建临时项目");
        QString work = scratch.path();
        if (project.isEmpty()) {
            project = sampleProject(work);
            Job j{project, load(path(project, "project.json")), nullptr, {}};
            j.cfg["atOnly"] = true;
            run(j);
        }
        auto root = path(project, "runs/" + load(path(project, "latest.json"))["id"].toString());
        auto settings = load(path(project, "project.json"));
        for (auto k : {"controlDraft", "gcp", "baseline", "roi", "meshRoi", "water", "cacheDir"})
            settings.remove(k);
        settings["name"] = "像控点交互测试";
        Window owner(work);
        auto persist = [&](Json data) { save(path(work, "project.json"), data); };
        persist(settings);
        Editor e(&owner, settings, work, root);
        e.persist = persist;
        e.resize(1540, 1000);
        e.show();
        e.activateWindow();
        QApplication::processEvents();
        require(e.poses.size() >= 3 && e.epsg, "需要带定位的空三成果");
        checkImport(&e, work, e.epsg);
        // Round-trip projections of real sparse geometry, not survey control.
        auto &s = e.atlas->scene;
        QList<GroundPoint> refs;
        for (auto &p : s.points) {
            GroundPoint a;
            a.xyz = p.p + s.origin;
            a.name = QString("Test %1").arg(refs.size() + 1);
            if (!refs.empty() && cv::norm(a.xyz - refs[0].xyz) < 4)
                continue;
            if (refs.size() == 2 &&
                cv::norm((refs[1].xyz - refs[0].xyz).cross(a.xyz - refs[0].xyz)) < 30)
                continue;
            auto projection = predictGround(a, s, e.poses, e.epsg, false);
            if (projection.pixels.size() < 4)
                continue;
            for (auto id : projection.pixels.keys().mid(0, 6)) {
                auto uv = projection.pixels[id];
                a.uv[QString::number(id)] = Array{uv.x(), uv.y()};
            }
            refs << a;
            if (refs.size() == 4)
                break;
        }
        require(refs.size() == 4, "没有足够的多视角测试点");
        refs.last().check = true;
        refs.last().xyz[2] += 1.;
        e.points = refs;
        e.points[0].uv = {};
        e.refreshTable(0);
        auto raw = e.projection.pixels;
        e.filter->setCurrentIndex(1);
        require(e.strip->ids.size() == e.projection.pixels.size(), "带投影的影像筛选失败");
        e.strip->horizontalScrollBar()->setValue(0);
        int id = e.strip->ids.first();
        click(e.strip->viewport(), {50, 40});
        auto waitPhoto = [&] {
            waitFor([&] { return e.activePhoto == e.loadedId && !e.photo->image.isNull(); });
        };
        waitPhoto();
        auto center = [&] { return QPointF(e.photo->width() / 2., e.photo->height() / 2.); };
        require(e.activePhoto == id, "照片库选择错位");
        click(e.photo, center(), {12, 19});
        require(e.current()->uv.isEmpty(), "左键拖动不能刺点");
        e.photo->focusPin(true);
        click(e.photo, center());
        require(e.current()->uv.size() == 1 &&
                    QLineF(pinUV(e.current()->uv, id), raw[id]).length() < 1.e-7,
                "单击错位");
        if (!screenshot.isEmpty()) {
            auto manual = *e.current();
            e.limit->setValue(3);
            e.assist->setChecked(true);
            click(e.photo, center());
            qInfo() << "single-reference automatic matches" << e.current()->automatic.size();
            require(e.current()->uv.size() <= 3 &&
                        e.current()->uv.size() == 1 + e.current()->automatic.size() &&
                        e.current()->uv.value(QString::number(id)) ==
                            manual.uv.value(QString::number(id)),
                    "辅助刺点覆盖手工标记或超出数量");
            e.assist->setChecked(false);
            e.limit->setValue(9);
            *e.current() = manual;
            e.refreshTable(0);
        }
        e.saveDraft();
        {
            auto saved = load(path(work, "project.json"));
            Editor reopened(&owner, saved, work, root);
            require(saved["gcp"].toArray().isEmpty() && reopened.current()->uv == e.current()->uv,
                    "未完成的草稿污染已启用约束或读取错误");
        }
        e.activateWindow();
        QApplication::processEvents();
        e.order->setCurrentIndex(1);
        int next = e.strip->ids[(e.strip->ids.indexOf(id) + 1) % e.strip->ids.size()];
        key(e.photo, Qt::Key_Right);
        require(e.activePhoto == next, "右方向键没有按排序换片");
        waitPhoto();
        e.photo->fit();
        click(e.photo, e.photo->screenPoint(raw[next]));
        require(e.current()->uv.size() == 2 && e.projection.rms && *e.projection.rms < .02,
                "交会误差异常");
        e.filter->setCurrentIndex(2);
        require(e.strip->ids.size() == 2, "已刺筛选失败");
        key(e.photo, Qt::Key_Delete);
        require(e.current()->uv.size() == 1 && !e.current()->uv.contains(QString::number(next)) &&
                    e.activePhoto == id,
                "删除错片");
        e.filter->setCurrentIndex(1);
        e.order->setCurrentIndex(0);
        key(e.photo, Qt::Key_Down);
        require(e.current() == &e.points[1], "向下切点失败");
        key(e.photo, Qt::Key_Up);
        require(e.current() == &e.points[0], "向上切点失败");
        for (int other : e.strip->ids.mid(0, 3)) {
            e.choose(other);
            waitPhoto();
            e.photo->fit();
            click(e.photo, e.photo->screenPoint(raw[other]));
        }
        require(e.projection.rms && *e.projection.rms < .02 && e.projection.distance &&
                    *e.projection.distance < .01,
                "多视角实时误差错误");
        e.photo->focusPin(false);
        QApplication::processEvents();
        if (!screenshot.isEmpty())
            require(!QFileInfo::exists(screenshot) && e.grab().save(screenshot), "请指定新截图路径");
        e.mode->setCurrentIndex(1);
        require(e.filter->currentIndex() == 0 && !e.strip->ids.isEmpty(),
                "缩放模式错误继承了无投影筛选");
        e.ends = {GroundPoint{}, GroundPoint{}};
        e.ends[0].name = "S";
        e.ends[1].name = "E";
        e.refresh(false);
        waitPhoto();
        e.photo->fit();
        click(e.photo, center());
        require(e.start && e.ends[0].uv.empty(), "起点不是临时状态");
        e.photo->cancel();
        require(!e.start, "取消绘制失败");
        click(e.photo, center());
        click(e.photo, center() + QPointF(23, 12));
        require(e.ends[0].uv.size() == 1 && e.ends[1].uv.size() == 1, "起终点未成对记录");
        e.mode->setCurrentIndex(0);
        require(e.filter->currentIndex() == 1, "未恢复像控点的照片筛选");
        e.useAT->setChecked(true);
        e.usePos->setChecked(true);
        if (QFileInfo(path(root, "observations.bin")).size() <= 0) {
            QTimer::singleShot(0, &e, [] {
                auto box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
                if (box)
                    box->button(QMessageBox::No)->click();
            });
        }
        e.runAT(true);
        auto stats = load(path(e.batch, "quality.json"));
        qInfo() << "GCP editor" << e.poses.size() << stats["优化来源空三"] << stats["控制点数量"]
                << stats["像控联合 POS 数量"] << stats["检查点 RMS (m)"];
        if (QFileInfo(path(root, "observations.bin")).size() > 0) {
            qInfo() << stats["像控点优化方法"] << stats["联合平差同名观测"]
                    << stats["像控点联合平差迭代"] << stats["重投影 RMS (px)"];
            require(stats["联合平差同名观测"].toInt() > 0 && stats.contains("像控点联合平差迭代"),
                    "未读入原始同名点观测");
        }
        require(e.completed && stats["优化来源空三"].toString() == QFileInfo(root).fileName() &&
                    stats["控制点数量"].toInt() == 3 && stats["检查点数量"].toInt() == 1 &&
                    stats["像控联合 POS 数量"].toInt() > 0 && stats["检查点 RMS (m)"].toDouble() > .5 &&
                    !load(path(work, "project.json"))["controlDraft"].toObject()["pending"].toBool(),
                "优化来源、POS 先验或独立检查点错误");
    }
};
} // namespace mg
