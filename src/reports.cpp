#include "ui.h"

namespace mg {
namespace {
// The receiver may advertise ticket status and, after reconstruction,
// a result page. Never persist credentials or follow a redirect to a new host.
QString receiptUrl(const QUrl &origin, QString relative) {
    auto parsed = QUrl(relative, QUrl::StrictMode);
    auto ref = origin.resolved(parsed);
    if (relative.isEmpty() || !parsed.isValid() || !ref.isValid() || ref.scheme() != "https" ||
        ref.host().isEmpty() || ref.host() != origin.host() || ref.port(443) != origin.port(443) ||
        !ref.userInfo().isEmpty() || ref.hasQuery() || ref.hasFragment() || ref.path().isEmpty() ||
        ref.toEncoded().size() > 2048)
        return {};
    return ref.toString(QUrl::FullyEncoded);
}
QString resultDirectory(QVariantMap ticket, Json job) {
    QString batch = job["batch"].toString();
    auto root = ticket["project"].toString();
    if (job["status"] != "完成" || job["project"].toString() != QFileInfo(root).canonicalFilePath() ||
        batch.isEmpty() || batch.startsWith('.') || QFileInfo(batch).fileName() != batch)
        return {};
    QFileInfo info(path(root, "runs/" + batch));
    if (!info.isDir() || info.isSymLink() || !QFileInfo(path(info.filePath(), "quality.json")).isFile())
        return {};
    return info.absoluteFilePath();
}
Json ticketState(QVariantMap t) {
    auto file = t["task"].toString();
    if (file.isEmpty())
        return {};
    try {
        QFileInfo info(file);
        if (info.isFile() && !info.isSymLink() && info.size() < 1024 * 1024) {
            auto data = load(file);
            if (data["project"].toString() == QFileInfo(t["project"].toString()).canonicalFilePath())
                return data;
        }
    } catch (const std::exception &) {
    }
    return {{"status", "共享记录不可用"}};
}
} // namespace
void Window::reports() {
    QDialog box(this);
    box.setWindowTitle(uiText("异常报告"));
    box.resize(950, 450);
    QVBoxLayout body(&box);
    QTableWidget table(0, 6);
    table.setHorizontalHeaderLabels({"标题", "重建任务", "单号", "创建时间", "当前状态", "操作"});
    table.setEditTriggers(QAbstractItemView::NoEditTriggers);
    table.setSelectionBehavior(QAbstractItemView::SelectRows);
    table.setSelectionMode(QAbstractItemView::SingleSelection);
    table.verticalHeader()->hide();
    table.horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table.horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    table.horizontalHeader()->setSectionResizeMode(5, QHeaderView::ResizeToContents);
    body.addWidget(&table);
    QVariantList tickets;
    auto updateRows = [&] {
        for (int i = 0; i < tickets.size(); ++i) {
            auto t = tickets[i].toMap();
            if (t["task"].toString().isEmpty())
                continue;
            auto data = ticketState(t);
            auto msg = data["status"].toString();
            if (msg == "进行中")
                msg += QString(" %1%").arg(data["progress"].toInt());
            table.item(i, 4)->setText(msg);
        }
    };
    auto refresh = [&] {
        tickets = QSettings().value("diagnostics/history").toList();
        table.setRowCount(0);
        table.setRowCount(tickets.size());
        for (int i = 0; i < tickets.size(); ++i) {
            auto t = tickets[i].toMap();
            int c = 0;
            for (auto key : {"title", "name", "number", "time", "state"}) {
                auto item = new QTableWidgetItem(t[key].toString());
                item->setToolTip(item->text().toHtmlEscaped());
                table.setItem(i, c++, item);
            }
            table.setCellWidget(
                i, 5,
                button(
                    "查看详情",
                    [&, t, i] {
                        auto data = ticketState(t);
                        QString result = resultDirectory(t, data);
                        QDialog details(&box);
                        details.setWindowTitle(uiText("报告详情"));
                        QVBoxLayout layout(&details);
                        QPlainTextEdit preview;
                        preview.setReadOnly(true);
                        preview.setPlainText(t["title"].toString() + "\n" + t["project"].toString() +
                                             "\n" + t["number"].toString() + "\n" +
                                             data["status"].toString(t["state"].toString()) + "\n" +
                                             data["message"].toString() + "\n" + result);
                        layout.addWidget(&preview);
                        auto receipt = t["receipt"].toString();
                        QNetworkAccessManager service;
                        if (!receipt.isEmpty()) {
                            auto query = new QPushButton(uiText("查询接收方处理状态"));
                            auto link = button("在浏览器中查看返回成果", [&] {
                                auto file = preview.property("result").toString();
                                require(!file.isEmpty() && !QSettings().value("offline").toBool(),
                                        "离线时无法打开成果链接");
                                if (QMessageBox::question(&details, "打开结果页面", file.toHtmlEscaped(),
                                                          QMessageBox::Yes | QMessageBox::Cancel,
                                                          QMessageBox::Cancel) == QMessageBox::Yes)
                                    require(QDesktopServices::openUrl(QUrl(file)), "浏览器打开失败");
                            });
                            link->setEnabled(false);
                            query->setToolTip(receipt.toHtmlEscaped());
                            layout.addWidget(query);
                            auto automatic = new QCheckBox(uiText("每 30 秒刷新接收方状态"));
                            layout.addWidget(automatic);
                            auto timer = new QTimer(automatic);
                            timer->setInterval(30000);
                            connect(automatic, &QCheckBox::toggled, timer, [timer](bool active) {
                                if (active)
                                    timer->start();
                                else
                                    timer->stop();
                            });
                            connect(timer, &QTimer::timeout, &details, [query] {
                                if (query->isVisible() && query->isEnabled() &&
                                    !QSettings().value("offline").toBool())
                                    query->click();
                            });
                            layout.addWidget(link);
                            connect(query, &QPushButton::clicked, &details, [&, query, link, receipt] {
                                guarded(&details, [&] {
                                    require(!QSettings().value("offline").toBool(),
                                            "离线时不能查询报告");
                                    QUrl origin(receipt, QUrl::StrictMode);
                                    require(receiptUrl(origin, receipt) == receipt, "报告查询地址无效");
                                    QNetworkRequest req(origin);
                                    req.setTransferTimeout(15000);
                                    req.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                                                     QNetworkRequest::ManualRedirectPolicy);
                                    auto reply = service.get(req);
                                    query->setEnabled(false);
                                    link->setEnabled(false);
                                    connect(reply, &QNetworkReply::readyRead, query, [reply] {
                                        if (reply->bytesAvailable() > 65536)
                                            reply->abort();
                                    });
                                    connect(
                                        reply, &QNetworkReply::finished, query,
                                        [&, query, link, origin, reply] {
                                            reply->deleteLater();
                                            query->setEnabled(true);
                                            auto result =
                                                QJsonDocument::fromJson(reply->read(65537)).object();
                                            auto status = result["status"].toString().trimmed().left(60);
                                            if (reply->error() != QNetworkReply::NoError ||
                                                reply->attribute(
                                                         QNetworkRequest::HttpStatusCodeAttribute)
                                                        .toInt() != 200 ||
                                                result["ticket"].toVariant().toString() !=
                                                    t["number"].toString() ||
                                                status.isEmpty()) {
                                                preview.appendPlainText("查询失败或返回单号不符");
                                                return;
                                            }
                                            auto url =
                                                receiptUrl(origin, result["resultUrl"].toString());
                                            link->setEnabled(!url.isEmpty());
                                            preview.setProperty("result", url);
                                            preview.appendPlainText(
                                                status + "\n" + result["message"].toString().left(2048) +
                                                "\n" + url);
                                            auto updated = tickets.at(i).toMap();
                                            updated["state"] = status;
                                            tickets[i] = updated;
                                            table.item(i, 4)->setText(status);
                                            QSettings().setValue("diagnostics/history", tickets);
                                        });
                                });
                            });
                        }
                        if (!result.isEmpty())
                            layout.addWidget(button("打开返回的成果目录", [&] {
                                QDesktopServices::openUrl(QUrl::fromLocalFile(result));
                            }));
                        details.exec();
                    },
                    "flat"));
        }
        updateRows();
    };
    refresh();
    QTimer poll;
    connect(&poll, &QTimer::timeout, &box, updateRows);
    poll.start(3000);
    auto submit = button(
        "新建异常报告",
        [&] {
            reportDetail();
            refresh();
        },
        "primary");
    submit->setEnabled(!dir.isEmpty());
    body.addWidget(label("从具体任务中提交。共享重建记录每 3 秒刷新，支持从已返回查询地址的 HTTPS "
                         "回执查看状态和成果。列表仅保留本机最近 500 条。"));
    body.addLayout(
        row({submit,
             button("删除本机记录",
                    [&] {
                        int i = table.currentRow();
                        require(i >= 0 && i < tickets.size(), "请先选择一条记录");
                        if (QMessageBox::question(&box, "删除本机记录",
                                                  "仅移除本机条目，已提交的任务和报告将保留。继续吗？",
                                                  QMessageBox::Yes | QMessageBox::Cancel,
                                                  QMessageBox::Cancel) != QMessageBox::Yes)
                            return;
                        tickets.removeAt(i);
                        QSettings().setValue("diagnostics/history", tickets);
                        refresh();
                    }),
             button("关闭", [&] { box.accept(); })}));
    box.exec();
}
void Window::reportDetail() {
    auto root = dir;
    require(!root.isEmpty(), "请先进入异常任务");
    QDialog report(this);
    report.setWindowTitle(uiText("本地诊断报告 · 不会自动上传"));
    report.resize(940, 720);
    QVBoxLayout body(&report);
    QLineEdit title("重建异常 · " + cfg["name"].toString());
    title.setMaxLength(140);
    auto category = choices(uiItems({"重建失败", "成果异常", "软件异常", "其他"}));
    QLineEdit contact, detail;
    contact.setObjectName("reportContact");
    detail.setObjectName("reportDescription");
    contact.setPlaceholderText(uiText("可选 · 邮箱或电话"));
    contact.setMaxLength(160);
    detail.setMaxLength(2048);
    detail.setPlaceholderText(uiText("请描述复现步骤、预期与实际结果"));
    QDateTimeEdit incident(QDateTime::currentDateTime());
    incident.setDisplayFormat("yyyy-MM-dd HH:mm");
    body.addLayout(row({label("标题"), &title, category, &incident}));
    body.addLayout(row({&detail, &contact}));
    QListWidget files;
    for (auto id : QDir(path(root, "runs"))
                       .entryList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name | QDir::Reversed)) {
        auto location = path(root, "runs/" + id + "/quality.json");
        if (QFileInfo::exists(location))
            files.addItem("runs/" + id + "/quality.json");
    }
    for (auto file : QDir(path(root, "logs")).entryList({"*.log"}, QDir::Files | QDir::NoSymLinks))
        files.addItem("logs/" + file);
    files.setSelectionMode(QAbstractItemView::ExtendedSelection);
    QPlainTextEdit preview;
    preview.setObjectName("reportPreview");
    preview.setPlaceholderText("报告中如有敏感路径、坐标，可在这里删去后再保存或提交。");
    body.addWidget(&files);
    body.addWidget(&preview, 2);
    connect(&files, &QListWidget::itemSelectionChanged, &report, [&] {
        QString text;
        for (auto item : files.selectedItems()) {
            QFile file(path(root, item->text()));
            auto info = QFileInfo(file);
            if (info.isSymLink() ||
                !info.canonicalFilePath().startsWith(QFileInfo(root).canonicalFilePath() + "/") ||
                !file.open(QFile::ReadOnly))
                continue;
            if (text.size() > 16 * 1024 * 1024) {
                text += "\n日志过多，请缩小选择范围。";
                break;
            }
            if (file.size() > 512000)
                file.seek(file.size() - 512000);
            text += "\n" + item->text() + "\n" + QString::fromUtf8(file.readAll());
        }
        preview.setPlainText(text);
    });
    if (files.count())
        files.setCurrentRow(0);
    body.addLayout(
        row({button("将表单加入预览",
                    [&] {
                        require(!title.text().trimmed().isEmpty() && !detail.text().trimmed().isEmpty(),
                                "请填写标题和问题说明");
                        QString head = QString("标题  %1\n类型  %2\n异常时间  %3\n说明  %4\n")
                                           .arg(title.text().trimmed(), category->currentText(),
                                                incident.text(), detail.text().trimmed());
                        if (!contact.text().trimmed().isEmpty())
                            head += "联系方式  " + contact.text().trimmed() + "\n";
                        auto body = preview.toPlainText();
                        const QString divider = "\n--- Mapping GS ---\n";
                        if (body.startsWith("标题  ") && body.contains(divider))
                            body = body.mid(body.indexOf(divider) + divider.size());
                        preview.setPlainText(head + divider + body);
                    }),
             button("隐藏本机路径",
                    [&] {
                        auto text = preview.toPlainText();
                        text.replace(root, "[项目]");
                        if (QDir::homePath().size() > 1)
                            text.replace(QDir::homePath(), "[用户目录]");
                        preview.setPlainText(text);
                    }),
             label("默认仅含预览，每份日志保留末尾 512 KB。")}));
    QCheckBox packaged(uiText("使用 ZIP 诊断包")), raw(uiText("附上选中记录的原文件"));
    QStringList screenshots;
    auto names = label("", "fine");
    names->setWordWrap(true);
    names->setTextFormat(Qt::PlainText);
    raw.setEnabled(false);
    auto pictures = button("选择截图", [&] {
        auto list = QFileDialog::getOpenFileNames(&report, uiText("选择截图"), {},
                                                  "PNG / JPEG (*.png *.jpg *.jpeg)");
        if (list.empty())
            return;
        require(list.size() <= 32, "最多 32 个附件");
        screenshots = list;
        QStringList files;
        for (auto &f : list)
            files << QFileInfo(f).fileName();
        names->setText(files.join("  "));
    });
    pictures->setEnabled(false);
    connect(&packaged, &QCheckBox::toggled, &report, [&](bool enabled) {
        raw.setEnabled(enabled);
        pictures->setEnabled(enabled);
        if (!enabled) {
            raw.setChecked(false);
            screenshots.clear();
            names->clear();
        }
    });
    body.addLayout(row({&packaged, &raw, pictures, button("清除截图", [&] {
                            screenshots.clear();
                            names->clear();
                        })}));
    body.addWidget(names);
    body.addWidget(
        label("隐藏路径只修改预览。原文件和截图可能包含路径、坐标、联系方式及照片元数据。", "fine"));
    auto originals = [&] {
        QStringList selected;
        if (raw.isChecked()) {
            for (auto item : files.selectedItems())
                selected << item->text();
            require(!selected.empty(), "请先选择记录");
        }
        return selected;
    };
    auto contents = [&] {
        auto text = preview.toPlainText().toUtf8();
        return packaged.isChecked() ? diagnosticArchive(text, root, originals(), screenshots) : text;
    };
    auto counts = label("", "fine");
    auto summary = [&] {
        counts->setText(QString("已选择 %1 份记录，预览共 %2 字节")
                            .arg(files.selectedItems().size())
                            .arg(preview.toPlainText().toUtf8().size()));
    };
    connect(&preview, &QPlainTextEdit::textChanged, &report, summary);
    summary();
    body.addWidget(counts);
    body.addWidget(button("导出报告到本地", [&] {
        require(!preview.toPlainText().isEmpty(), "请先选择报告");
        auto dest = QFileDialog::getSaveFileName(&report, uiText("导出报告到本地"),
                                                 packaged.isChecked() ? "mapping-report.zip"
                                                                      : "mapping-report.txt");
        if (dest.isEmpty())
            return;
        QSaveFile out(dest);
        auto bytes = contents();
        require(out.open(QFile::WriteOnly) && out.write(bytes) == bytes.size() && out.commit(),
                "导出失败");
    }));
    body.addWidget(button("在浏览器中联系大疆行业支持（不发送报告）", [] {
        require(!QSettings().value("offline").toBool(), "请先关闭离线模式");
        require(QDesktopServices::openUrl(QUrl("https://enterprise.dji.com/support-contact-us")),
                "未能打开浏览器");
    }));
    QLineEdit address;
    address.setObjectName("reportDestination");
    address.setPlaceholderText("可选 · 填写自有技术支持的 HTTPS 接收地址");
    QNetworkAccessManager sender;
    QPointer<QNetworkReply> upload;
    QLabel status;
    auto track = [&](QString text, QString number, QString state, QString task = QString(),
                     QString receipt = QString()) {
        QVariantMap entry{{"project", root},
                          {"name", cfg["name"].toString()},
                          {"time", QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss")},
                          {"title", text},
                          {"number", number},
                          {"state", state},
                          {"task", task},
                          {"receipt", receipt}};
        auto history = QSettings().value("diagnostics/history").toList();
        history.prepend(entry);
        QSettings().setValue("diagnostics/history", history.mid(0, 500));
    };
    auto retry = button("交给共享节点重建", [&] {
        require(active != dir && state.value(dir) != "排队", "请先等待当前任务结束");
        QString share =
            QFileDialog::getExistingDirectory(&report, "选择已部署工作节点的受信共享根目录",
                                              QSettings().value("sharedPath", workspace).toString());
        if (share.isEmpty())
            return;
        require(!title.text().trimmed().isEmpty(), "请填写报告标题");
        if (QMessageBox::question(&report, "共享重建",
                                  "共享目录中的节点将读取此项目和素材，在项目下生成新的重建批次。\n不会"
                                  "提交报告预览或联系 DJI。确认排队？",
                                  QMessageBox::Yes | QMessageBox::Cancel,
                                  QMessageBox::Cancel) != QMessageBox::Yes)
            return;
        store();
        verifyShared(share, root);
        auto file = enqueueShared(share, root, false);
        track(title.text().trimmed(), QFileInfo(file).fileName().section('.', 0, 0), "排队", file);
        report.accept();
    });
    body.addLayout(row({retry, label("仅适用于共享目录中的项目，需已部署本程序的工作节点。")}));

    auto send = button("提交报告", [&] {
        require(!upload, "正在提交，请稍候");
        require(!QSettings().value("offline").toBool(), "离线模式下不提交报告");
        auto itemTitle = title.text().trimmed();
        require(!itemTitle.isEmpty(), "请填写报告标题");
        QByteArray bytes = contents();
        require(!bytes.trimmed().isEmpty() && bytes.size() <= 16 * 1024 * 1024,
                "请核对内容，报告上限 16 MiB");
        QUrl url(address.text().trimmed(), QUrl::StrictMode);
        require(url.isValid() && url.scheme() == "https" && !url.host().isEmpty() &&
                    url.userInfo().isEmpty() && !url.hasFragment(),
                "请输入有效的 HTTPS 接收地址");
        auto message =
            QString("将发送预览框内的全部文本（%1 字节）至 %2。请先删去敏感信息。不会附加其他文件。")
                .arg(bytes.size())
                .arg(url.toDisplayString().toHtmlEscaped());
        if (packaged.isChecked()) {
            auto list = originals();
            for (auto &p : screenshots)
                list << QFileInfo(p).fileName();
            message =
                QString("将发送 ZIP 诊断包（%1 字节）至 %2。包含预览及 %3 个未经隐藏的原始附件。<br>%4")
                    .arg(bytes.size())
                    .arg(url.toDisplayString().toHtmlEscaped())
                    .arg(list.size())
                    .arg(list.join("\n").toHtmlEscaped().replace("\n", "<br>"));
        }
        if (QMessageBox::question(&report, "确认报告接收方", message,
                                  QMessageBox::Yes | QMessageBox::Cancel,
                                  QMessageBox::Cancel) != QMessageBox::Yes)
            return;
        QNetworkRequest request(url);
        request.setTransferTimeout(30000);
        request.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                             QNetworkRequest::ManualRedirectPolicy);
        request.setHeader(QNetworkRequest::ContentTypeHeader,
                          packaged.isChecked() ? "application/zip" : "text/plain; charset=utf-8");
        upload = sender.post(request, bytes);
        status.setText("正在提交…");
        connect(upload.data(), &QNetworkReply::uploadProgress, &status, [&](qint64 n, qint64 total) {
            if (total > 0)
                status.setText(QString("%1 %").arg(100 * n / total));
        });
        connect(upload.data(), &QNetworkReply::readyRead, &status, [&] {
            if (upload && upload->bytesAvailable() > 65536)
                upload->abort();
        });
        connect(upload.data(), &QNetworkReply::finished, &status, [&, itemTitle, url] {
            int http = upload->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
            bool ok = upload->error() == QNetworkReply::NoError && http >= 200 && http < 300;
            status.setText(ok ? "报告已提交" : QString("未提交成功 · HTTP %1").arg(http));
            if (ok) {
                auto reply = QJsonDocument::fromJson(upload->read(16384)).object();
                QString ticket = reply["ticket"].toVariant().toString().left(96);
                auto receipt =
                    ticket.isEmpty() ? QString() : receiptUrl(url, reply["statusUrl"].toString());
                track(itemTitle, ticket.isEmpty() ? "—" : ticket, "已提交", {}, receipt);
            }
            upload->deleteLater();
            upload = nullptr;
        });
    });
    body.addLayout(row({&address, send,
                        button("取消提交",
                               [&] {
                                   if (upload)
                                       upload->abort();
                               }),
                        &status}));
    report.exec();
}
} // namespace mg
