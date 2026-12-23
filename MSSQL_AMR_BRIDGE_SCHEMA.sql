-- Daekhon / Lab2M AMR handshake test schema
IF DB_ID(N'DB_AMR') IS NULL
    CREATE DATABASE [DB_AMR];
GO
USE [DB_AMR];
GO
IF OBJECT_ID(N'dbo.TB_AMR', N'U') IS NULL
BEGIN
    CREATE TABLE dbo.TB_AMR (
        amr_id VARCHAR(50) NOT NULL PRIMARY KEY,
        amr_docking INT NOT NULL DEFAULT(0),
        amr_move INT NOT NULL DEFAULT(0),
        amr_moving INT NOT NULL DEFAULT(0),
        amr_move_complete INT NOT NULL DEFAULT(0),
        amr_currentP NVARCHAR(128) NOT NULL DEFAULT(N''),
        amr_targetP NVARCHAR(128) NOT NULL DEFAULT(N''),
        amr_charge DECIMAL(5,2) NOT NULL DEFAULT(0)
    );
END;
GO
IF NOT EXISTS (SELECT 1 FROM dbo.TB_AMR WHERE amr_id='Lab2m')
    INSERT INTO dbo.TB_AMR (amr_id) VALUES ('Lab2m');
GO

-- Manual movement test example:
-- UPDATE dbo.TB_AMR
-- SET amr_targetP='CP7', amr_move_complete=0, amr_move=1
-- WHERE amr_id='Lab2m';
